import math, logging
import sys
from metacar import SceneAPI, VehicleControl, GearMode, Vector3

# 日志
logging.basicConfig(
    level=logging.INFO,
    format="[%(asctime)s] [%(name)s] [%(levelname)s]\n%(message)s",
    handlers=[
        logging.StreamHandler(),
        logging.FileHandler("log/autodriver.log", encoding="utf-8")
    ]
)
logger = logging.getLogger(__name__)


MAX_ACC = 5.0  # 设置最大加速度限制
TARGET_SPEED = 5.0  # 设定目标车速

def calc_steering(pos: Vector3, yaw: float, speed: float,
                  trajectory: list[Vector3]) -> float:
    """
    预瞄点跟踪

    :param pos:车辆位置信息
    :param yaw:车辆方向信息
    :param speed:车辆速度信息
    :param trajectory:车辆轨迹点信息

    :return:
    """
    # 空，就不转向
    if not trajectory:
        return 0.0

    k = 0.5
    # 设置一个下限，防止低速趋于0导致抖动
    ahead_dis = max(1.5, k*speed)
    # 保底，当轨迹中所有点都在最小范围内时取最后哦一个点作为目标点
    target = trajectory[-1]
    for p in trajectory:
        if math.dist(p, pos) > ahead_dis:
            target = p
            break
    # 目标点与当前车辆点的夹角
    theta1 = (target - pos).yaw_rad()
    # 计算车头到目标点需要转的角度，即误差
    # theta2 = (theta1 - yaw)
    # if theta2 > math.pi:
    #     theta2 -= 2*math.pi
    # elif theta2 < -math.pi:
    #     theta2 += 2*math.pi
    theta2 = (theta1 - yaw) % (2 * math.pi)
    if theta2 > math.pi:
        theta2 -= 2 * math.pi
    # steering为负，左转；为正，右转
    # 一般车最大转角45°
    # 乘2让转向响应更快
    steering = math.degrees(-theta2) / 45 * 2
    return max(-1.0, min(1.0, steering))




def main():
    # 创建API实例，将会占用5061与5063
    api = SceneAPI()
    # 等待，直到接通仿真器
    api.connect()
    logger.info("已连接到仿真器")

    # 获取仿真器提供的信息
    static_data = api.get_scene_static_data()
    logger.info(f"场景信息={static_data.sub_scenes}\n"
                f"是否使用vla={static_data.vla_extension is not None}\n"
                f"路线点数量={len(static_data.route)}\n"
                f"路线数量={len(static_data.roads)}")

    try:
        for index, (msg, frames) in enumerate(api.main_loop()):
            st = msg.scene_status  # 场景状态
            pose = msg.pose_gnss  # 车辆位姿
            speed = msg.main_vehicle.speed  # 车辆速度

            if index % 30 == 0:
                logger.info(
                    f"{index} {st.sub_scene_name}\n"
                    f"用时{st.used_time} 时长限制{st.time_limit}\n"
                    f"位置({pose.pos_x}, {pose.pos_y}) 航向{pose.ori_z}\n"
                    f"障碍点数{len(msg.obstacles)} 轨迹点数{len(msg.trajectory)}"
                )
            # 设置控制指令
            control = VehicleControl()
            control.gear = GearMode.DRIVE  # 驾驶挡位

            # 设置纵向加速度，做一个比例控制和限制数值
            acc = max(-MAX_ACC, min(MAX_ACC, (TARGET_SPEED - speed) * 0.5))
            if acc >= 0.0:
                # 加速度大于零，需要踩油门
                control.throttle, control.brake = min(1.0, acc/3.0), 0.0
            else:
                # 加速度小于零，说明需要刹车
                control.throttle, control.brake = 0.0, min(-acc/5.0, 1.0)

            # 对于横向，即转向
            if msg.trajectory:
                pos = Vector3(pose.pos_x, pose.pos_y, pose.pos_z)
                yaw = -math.radians(pose.ori_z)  # 这里和定义相关，ori_z>0表示顺时针旋转
                control.steering = calc_steering(pos, yaw, speed, msg.trajectory)

            api.set_vehicle_control(control)  # 发送运动命令，相当于ros2的publish

    except KeyboardInterrupt:
        logger.info("人为中断程序")
    except Exception as ex:
        logger.exception(f"主循环异常")
        sys.exit(1)
    finally:
        try:
            api.set_vehicle_control(
                VehicleControl(brake=1.0, throttle=0.0, steering=0.0, gear=GearMode.PARKING)
            )
            logger.info("停车")
        except Exception:
            logger.exception("停车异常")




if __name__ == "__main__":
    main()
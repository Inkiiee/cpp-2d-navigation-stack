#include <QApplication>
#include <QTimer>
#include <thread>
#include <memory>

#include "bridge.h"
#include "imu_receive_node.hpp"
#include "slam.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_receive_node.hpp"
#include "odom_receive_node.hpp"
#include "plan_receive_node.hpp"
#include "ros_publisher_node.hpp"

int main(int argc, char *argv[])
{
    //rclcpp 초기화
    rclcpp::init(argc, argv);

    //Qt 초기화
    std::vector<std::string> non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
    std::vector<char *> non_ros_args_c_strings;
    for (auto & arg : non_ros_args)
        non_ros_args_c_strings.push_back(&arg.front());
    int non_ros_argc = static_cast<int>(non_ros_args_c_strings.size());
    QApplication app(non_ros_argc, non_ros_args_c_strings.data());

    Bridge bridge;
    // SLAM 프로세스의 ROS 입출력과 파라미터는 모두 이 노드 하나에 있다(기본 이름 cpp_2d_slam).
    // 파라미터 YAML 섹션이 하나면 되고, launch에서 name=으로 이름을 바꿔도 겹칠 노드가 없다.
    auto ros_node = std::make_shared<RosPublisherNode>();
    auto slam_system = std::make_unique<rcl_slam::SlamSystem>(&bridge, ros_node);

    // 입력 구독은 같은 노드에 붙는 도우미다. 구독마다 상호배제 콜백 그룹을 따로 둔다.
    auto receiver = std::make_shared<LaserScan>(&bridge, ros_node);
    auto odomLoader = std::make_shared<OdomLoader>(&bridge, ros_node);
    auto imuLoader = std::make_shared<ImuLoader>(&bridge, ros_node);
    auto planReceiver = std::make_shared<PlanPathSubscriber>(&bridge, ros_node);

    // 콜백 그룹이 구독마다 나뉘어 있으므로 여러 스레드로 돌린다. 스캔 deskew가 도는 동안에도
    // odom/IMU 콜백이 막히지 않는다. Bridge의 공유 상태는 pose_mutex_로, map→odom 재발행은
    // 자체 mutex로 보호된다.
    rclcpp::executors::MultiThreadedExecutor ros_executor;
    ros_executor.add_node(ros_node);

    std::thread t1([&ros_executor](){
        ros_executor.spin();
    });

    QTimer shutdown_timer;
    QObject::connect(&shutdown_timer, &QTimer::timeout, &app, [&app](){
        if(!rclcpp::ok()){
            app.quit();
        }
    });
    shutdown_timer.start(50);

    int ret = app.exec();

    //종료.
    if(rclcpp::ok()){
        rclcpp::shutdown();
    }
    if(t1.joinable()){
        t1.join();
    }
    return ret;
}

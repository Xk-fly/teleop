package com.example.demo1.controller;

import org.springframework.messaging.handler.annotation.MessageMapping;
import org.springframework.stereotype.Controller;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

@Controller
public class RobotController {

    // 创建一个单线程池，防止指令过多导致系统卡死
    // 这样指令会按顺序快速丢给操作系统，而不会阻塞 WebSocket 接收线程
    private final ExecutorService executor = Executors.newSingleThreadExecutor();

    @MessageMapping("/move")
    public void moveRobot(Map<String, Double> cmd) {
        // 1. 解析参数
        Double linearX = cmd.getOrDefault("v", 0.0); // 前后速度
        Double angularZ = cmd.getOrDefault("w", 0.0); // 旋转速度

        // ✅ 新增：解析横向移动速度 (y轴)
        Double linearY = cmd.getOrDefault("y", 0.0);

        // 2. 异步提交任务，不阻塞主线程
        executor.submit(() -> {
            // ✅ 传入 y 参数
            executeRosCommand(linearX, angularZ, linearY);
        });
    }

    // ✅ 修改方法签名，增加 Double y
    private void executeRosCommand(Double v, Double w, Double y) {
        try {
            // 构建 ROS2 命令
            // 提示：ros2 topic pub --once 启动开销较大

            // ✅ 修改 format 字符串：
            // 原来是: y: 0.0
            // 现在是: y: %.2f
            // 注意最后的参数顺序是: v, y, w (分别对应 linear.x, linear.y, angular.z)
            String rosCommand = String.format(
                    "source /opt/ros/humble/setup.bash && " +
                            "export ROS_DOMAIN_ID=1 && " +
                            "ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist " +
                            "\"{linear: {x: %.2f, y: %.2f, z: 0.0}, angular: {x: 0.0, y: 0.0, z: %.2f}}\" > /dev/null 2>&1",
                    v, y, w
            );

            ProcessBuilder builder = new ProcessBuilder();
            // 这里的 > /dev/null 2>&1 非常重要！丢弃输出，防止缓冲区填满导致挂起
            builder.command("bash", "-c", rosCommand);

            // ✅ 启动后立刻不管，不要 waitFor()！
            builder.start();

            // 简单的日志（仅供调试，频率高时建议注释掉）
            // System.out.println("发送ROS指令: v=" + v + ", w=" + w + ", y=" + y);

        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}
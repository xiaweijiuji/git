# 挑战任务 7：launch 事件机制与 ROS2 lifecycle 在"管理节点状态"上的异同

launch 的事件机制只看得到进程——节点起来、退出、退出码，所以它负责按顺序起停和收尾，却管不到节点内部，也没法让节点停在"配好了但还没激活"的状态。lifecycle 是节点自带的状态机（`unconfigured → inactive → active → finalized`），切换由节点自己执行、外部只能请求，因此能安全地"加载但不激活"。一句话：launch 管进程何时出现与消失，lifecycle 管节点以什么状态活着。

参考：<https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Event-Handlers.html>、<https://docs.ros.org/en/humble/p/rclcpp/>

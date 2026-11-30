"""HIL 测试框架包（路线 A：真板 + 上位机）。

框架分层：
  - transport：I/O 通道抽象（串口 / USB-CAN）
  - protocol：协议组帧/校验（CRC16、遥控帧）
  - inject：向板子注入激励（遥控帧等）
  - monitor：监听 + 断言（CAN 监听器、断言库）
  - cases：具体测试用例
"""

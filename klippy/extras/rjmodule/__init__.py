from configfile import ConfigWrapper
import logging
from klippy import Printer
from .tcp import TCPServer
from gcode import GCodeCommand
from toolhead import ToolHead
# 锐捷控制器模块
class rjmodule:
    def __init__(self, config:ConfigWrapper):
        logging.info("锐捷Klippy扩展模块开始初始化")
        self.config = config
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.gcode = printer.lookup_object("gcode")
        self.printer.add_object('tcpserver', TCPServer(self.config))
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        self._startTCP()
    def _handle_ready(self):
        logging.debug("锐捷模块准备就绪")
    def _handle_shutdown(self):
        logging.debug("锐捷模块已停机")
    def _startTCP(self):
        # 注册事件回调
        def on_connected(addr):
            logging.info(f"\n✅ 客户端 {addr} 连接成功")

        def on_disconnected(addr):
            logging.info(f"\n❌ 客户端 {addr} 断开连接")

        def on_message(addr, msg):
            logging.info(f"\n📩 收到客户端 {addr} 消息: {msg}")
            if msg == "test1":
                logging.info("收到测试任务1")
                tcp = self.printer.lookup_object('tcpserver')
                logging.info("测试任务1 Over")
            if msg == "test2":
                logging.info("收到测试任务2")
                toolhead : ToolHead= self.printer.lookup_object("toolhead")
                gcode = self.printer.lookup_object("gcode")
                gcode.run_script("MANUAL_STEPPER STEPPER=motor7 MOVE=20 SPEED=50")
                logging.info("测试任务2 Over")
            if msg == "G28 X":
                # 获取GCode对象（提前缓存，避免重复lookup）
                
                
                def run_g28_x(eventtime):
                    try:
                        self.gcode.run_script("G28 X")
                        logging.info("✅ 执行G28 X成功")
                    except Exception as e:
                        logging.error(f"❌ 执行G28 X失败: {str(e)}")
                # Klipper PollReactor正确的主线程注册方式
                self.reactor.register_callback(run_g28_x)
            if msg == "reset":
                gcode = self.printer.lookup_object("gcode")
                # 发送 G28 X（仅归位 X 轴）
                gcode.run_script("FIRMWARE_RESTART")
            if msg == "test3":
                def run(eventtime):
                    try:
                        self.gcode.run_script("G1 X0.5 F100")
                        logging.info("✅ 执行G1 成功")
                    except Exception as e:
                        logging.error(f"❌ 执行G1 失败: {str(e)}")
                self.reactor.register_callback(run)
        def on_heartbeat_lost(addr):
            logging.info(f"\n🔴 客户端 {addr} 心跳丢失！")

        server = self.printer.lookup_object("tcpserver")
        server.register_connected_event(on_connected)
        server.register_disconnected_event(on_disconnected)
        server.register_message_event(on_message)
        server.register_heartbeat_lost_event(on_heartbeat_lost)

        # 启动服务器（异步非阻塞）
        try:
            server.start()
        except KeyboardInterrupt:
            server.stop()
            logging.warning("\n👋 服务器已手动停止")
            # 注册事件回调






def load_config(config:ConfigWrapper):
    port = config.getint("tcpPort")
    interval = config.getint("interval")
    timeout = config.getint("timeout")
    ack = config.get("ack")
    return rjmodule(config)

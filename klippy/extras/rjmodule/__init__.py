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
        self.printer.add_object('tcpserver', TCPServer(self.config))
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        self._startTCP()
    def _handle_ready(self):
        logging.debug("锐捷模块准备就绪,启动tcp服务")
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
                # 3. 准备调用参数
                target_coord = [10.0, 20.0, 0.0, None]
                speed = 50.0
                force_home_then_move(self.printer, target_coord, speed)
                logging.info("测试任务2 Over")
            if msg == "G28 X":
                gcode = self.printer.lookup_object("gcode")
                # 发送 G28 X（仅归位 X 轴）
                gcode.run_script("G28 X")
            if msg == "reset":
                gcode = self.printer.lookup_object("gcode")
                # 发送 G28 X（仅归位 X 轴）
                gcode.run_script("FIRMWARE_RESTART")
        def force_home_then_move(printer, target_coord, speed):
            """
            强制归位轴并执行手动移动（修正PollReactor调用+解决归位检查错误）
            :param printer: Klipper Printer实例
            :param target_coord: 目标坐标 [X,Y,Z,E]，None表示不移动该轴
            :param speed: 移动速度（mm/s）
            """
            # 1. 获取核心实例
            toolhead: ToolHead = printer.lookup_object("toolhead")
            gcode = printer.lookup_object("gcode")
            reactor = printer.get_reactor()  # Klipper PollReactor实例
            kin = toolhead.get_kinematics()  # 运动学模块（处理归位状态）

            # 2. 定义主线程执行的核心逻辑（归位+移动）
            def _home_and_move():
                # 加GCode互斥锁，避免并发冲突
                with gcode.get_mutex():
                    try:
                        # 步骤1：强制执行归位（G28），更新归位状态（解决Must home axis first）
                        # 可指定轴：如gcode.run_script("G28 X Y") 仅归位X/Y轴
                        gcode.run_script("G28")  
                        
                        # 验证归位状态（可选）
                        homed_axes = kin.get_homed_axes()
                        print(f"已归位轴：{homed_axes}")  # 输出示例：{'x': True, 'y': True, 'z': True}
                        
                        # 步骤2：执行手动移动（此时归位完成，无归位检查错误）
                        toolhead.manual_move(target_coord, speed)
                        gcode.respond_info(f"✅ 归位并移动完成，目标坐标：{target_coord}")
                        
                    except CommandError as e:
                        # 捕获归位/移动异常并反馈
                        err_msg = f"❌ 归位/移动失败：{str(e)}"
                        gcode.respond_raw(f"!! {err_msg}")
                        logging.error(err_msg)
                        raise

            # 3. Klipper PollReactor 正确的线程安全调度（替换call_soon_threadsafe）
            # register_callback：将函数调度到Reactor主线程执行（核心修正）
            reactor.register_callback(_home_and_move)

            """
            临时标记轴为已归位，强制移动（跳过归位检查）
            :param printer: Klipper Printer实例
            :param target_coord: 目标坐标 [X,Y,Z,E]
            :param speed: 移动速度（mm/s）
            """
            toolhead: ToolHead = printer.lookup_object("toolhead")
            gcode = printer.lookup_object("gcode")
            reactor = printer.get_reactor()
            kin = toolhead.get_kinematics()
            def _force_move():
                with gcode.get_mutex():
                    try:
                        # 步骤1：临时标记所有轴为已归位（核心：跳过检查）
                        # 不同运动学（笛卡尔/三角洲）的homed_axes存储方式略有差异，以下是通用方式
                        kin.homed_axes = set("XYZ")  # 标记X/Y/Z为已归位；若仅X轴：set("X")
                        
                        # 步骤2：执行手动移动（此时不会触发归位检查）
                        toolhead.manual_move(target_coord, speed)
                        gcode.respond_info("强制移动完成（已跳过归位检查）：%s" % str(target_coord))
                        
                        # 可选：恢复归位状态（避免后续逻辑异常）
                        # kin.homed_axes = set()  # 还原为未归位
                        
                    except Exception as e:
                        gcode.respond_raw(f"!! 强制移动失败：{str(e)}")
                        raise
            reactor.call_soon_threadsafe(_force_move)
        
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

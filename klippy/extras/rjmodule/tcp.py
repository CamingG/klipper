import socket
import threading
import time
from typing import Callable, Optional
import logging
from configfile import ConfigWrapper

class TCPServer:
    def __init__(
        self, 
        config:ConfigWrapper
    ):
        self.host = "0.0.0.0"
        self.port =  config.getint("tcpPort")
        self.is_running = False
        
        # 服务器核心套接字与线程
        self.server_socket: Optional[socket.socket] = None  # 服务器监听套接字
        self.accept_thread: Optional[threading.Thread] = None  # 客户端连接接收线程

        # 单客户端限制相关
        self.current_client_socket = None  # 当前连接的客户端套接字
        self.current_client_addr = None    # 当前连接的客户端地址
        self.client_lock = threading.Lock()  # 客户端状态锁

        # 事件回调函数（用户可注册）
        self.on_message_received: Optional[Callable[[tuple, str], None]] = None  # 消息接收事件
        self.on_client_connected: Optional[Callable[[tuple], None]] = None       # 客户端连接事件
        self.on_client_disconnected: Optional[Callable[[tuple], None]] = None    # 客户端断开事件
        self.on_heartbeat_lost: Optional[Callable[[tuple], None]] = None         # 心跳丢失事件

        # 心跳校验相关配置
        self.heartbeat_key = config.get("ack")
        self.heartbeat_interval = config.getint("interval")
        self.heartbeat_timeout = config.getint("timeout")
        self.last_heartbeat_time = 0
        self.heartbeat_thread: Optional[threading.Thread] = None
        self.heartbeat_lock = threading.Lock()

    # ---------------- 事件注册方法 ----------------
    def register_message_event(self, callback: Callable[[tuple, str], None]) -> None:
        """注册「收到消息」事件回调"""
        self.on_message_received = callback

    def register_connected_event(self, callback: Callable[[tuple], None]) -> None:
        """注册「客户端连接成功」事件回调"""
        self.on_client_connected = callback

    def register_disconnected_event(self, callback: Callable[[tuple], None]) -> None:
        """注册「客户端断开连接」事件回调"""
        self.on_client_disconnected = callback

    def register_heartbeat_lost_event(self, callback: Callable[[tuple], None]) -> None:
        """注册「心跳丢失」事件回调"""
        self.on_heartbeat_lost = callback

    # ---------------- 心跳检测核心逻辑 ----------------
    def _start_heartbeat_check(self) -> None:
        """启动心跳检测线程（仅在客户端连接后启动）"""
        with self.heartbeat_lock:
            self.last_heartbeat_time = time.time()

        def heartbeat_check_loop():
            while self.is_running:
                with self.client_lock:
                    if not self.current_client_socket:
                        time.sleep(self.heartbeat_interval)
                        continue

                # 检查心跳超时
                with self.heartbeat_lock:
                    current_time = time.time()
                    time_diff = current_time - self.last_heartbeat_time

                if time_diff > self.heartbeat_timeout:
                    logging.warning(f"⚠️  客户端 {self.current_client_addr} 心跳丢失（{time_diff:.1f}秒未收到心跳）")
                    # 触发心跳丢失事件
                    if self.on_heartbeat_lost:
                        try:
                            self.on_heartbeat_lost(self.current_client_addr)
                        except Exception as e:
                            logging.error(f"❌ 心跳丢失事件回调执行异常: {e}")
                    
                    # 心跳丢失后主动断开客户端（如需关闭连接则取消注释）
                    # with self.client_lock:
                    #     if self.current_client_socket:
                    #         self.current_client_socket.close()
                    #         self.current_client_socket = None
                    #         self.current_client_addr = None
                    #     break

                time.sleep(self.heartbeat_interval)

        self.heartbeat_thread = threading.Thread(target=heartbeat_check_loop, daemon=True)
        self.heartbeat_thread.start()
        logging.info(
            f"🔍 客户端 {self.current_client_addr} 心跳检测已启动（间隔{self.heartbeat_interval}s，超时{self.heartbeat_timeout}s）"
        )

    def _stop_heartbeat_check(self) -> None:
        """停止心跳检测线程（客户端断开后调用）"""
        with self.heartbeat_lock:
            self.last_heartbeat_time = 0
        self.heartbeat_thread = None
        if self.current_client_addr:
            logging.info(f"🔍 客户端 {self.current_client_addr} 心跳检测已停止")

    def _update_heartbeat(self) -> None:
        """更新最后心跳时间（收到心跳/普通消息时调用）"""
        with self.heartbeat_lock:
            self.last_heartbeat_time = time.time()

    # ---------------- 客户端处理逻辑 ----------------
    def _handle_client(self, client_socket: socket.socket, client_addr: tuple) -> None:
        """处理单个客户端的连接（独立线程）"""
        self._start_heartbeat_check()

        # 触发连接成功事件
        if self.on_client_connected:
            try:
                self.on_client_connected(client_addr)
            except Exception as e:
                logging.error(f"❌ 连接事件回调执行异常: {e}")

        try:
            while self.is_running:
                # 设置超时，避免recv一直阻塞（可选，增强可控性）
                client_socket.settimeout(1.0)
                try:
                    data = client_socket.recv(1024)
                except socket.timeout:
                    continue  # 超时继续循环，不处理
                
                if not data:  # 客户端主动断开
                    break
                
                message = data.decode("utf-8").strip()
                
                # 心跳消息处理
                if message == self.heartbeat_key:
                    self._update_heartbeat()
                    logging.debug(f"📌 收到客户端 {client_addr} 心跳包: {message}")
                    # 可选：回复心跳确认
                    # client_socket.send("PONG".encode("utf-8"))
                    continue
                
                # 普通消息处理
                self._update_heartbeat()
                if self.on_message_received:
                    try:
                        self.on_message_received(client_addr, message)
                    except Exception as e:
                        logging.error(f"❌ 消息事件回调执行异常: {e}")

        except Exception as e:
            logging.error(f"❌ 客户端 {client_addr} 通信异常: {e}")
        finally:
            # 清理资源
            self._stop_heartbeat_check()
            
            # 触发断开连接事件
            if self.on_client_disconnected:
                try:
                    self.on_client_disconnected(client_addr)
                except Exception as e:
                    logging.error(f"❌ 断开事件回调执行异常: {e}")

            # 释放客户端连接状态
            with self.client_lock:
                self.current_client_socket = None
                self.current_client_addr = None
            client_socket.close()
            logging.info(f"🔌 客户端 {client_addr} 已断开连接")

    # ---------------- 服务器核心方法 ----------------
    def _accept_loop(self) -> None:
        """客户端连接接收循环（独立线程）"""
        self.server_socket.settimeout(1.0)  # 设置超时，方便退出循环
        while self.is_running:
            try:
                # 等待客户端连接
                client_socket, client_addr = self.server_socket.accept()
            except socket.timeout:
                continue  # 超时继续循环，检测是否需要停止
            except OSError as e:
                if self.is_running:  # 非主动停止的异常才记录
                    logging.error(f"❌ 接收客户端连接异常: {e}")
                break

            # 单客户端校验
            with self.client_lock:
                if self.current_client_socket is not None:
                    logging.warning(f"🚫 拒绝客户端 {client_addr} 连接：仅允许一个客户端同时在线")
                    # 回复拒绝信息并关闭连接
                    reject_msg = "服务器仅支持单客户端连接，当前已有客户端在线！".encode("utf-8")
                    try:
                        client_socket.send(reject_msg)
                    except:
                        pass
                    client_socket.close()
                    continue
                self.current_client_socket = client_socket
                self.current_client_addr = client_addr

            logging.info(f"🔌 客户端 {client_addr} 已连接")

            # 启动独立线程处理客户端通信
            client_thread = threading.Thread(
                target=self._handle_client,
                args=(client_socket, client_addr),
                daemon=True
            )
            client_thread.start()

    def start(self) -> None:
        """启动TCP服务器（多线程非阻塞）"""
        if self.is_running:
            logging.warning("⚠️  服务器已处于运行状态")
            return
        
        self.is_running = True

        # 创建服务器套接字
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # 端口复用

        try:
            # 绑定地址并监听
            self.server_socket.bind((self.host, self.port))
            self.server_socket.listen(5)  # 监听队列大小
        except Exception as e:
            logging.error(f"❌ 服务器启动失败: {e}")
            self.is_running = False
            self.server_socket = None
            return

        # 启动连接接收线程
        self.accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.accept_thread.start()

        logging.info(f"🚀 多线程TCP服务器已启动（单客户端+心跳校验），监听地址: {self.host}:{self.port}")
        logging.info(f"💡 心跳规则：客户端需发送「{self.heartbeat_key}」作为心跳包，超时{self.heartbeat_timeout}秒判定丢失")

    def stop(self) -> None:
        """停止TCP服务器"""
        if not self.is_running:
            logging.warning("⚠️  服务器已处于停止状态")
            return
        
        self.is_running = False
        logging.warning("⚠️  正在停止服务器...")

        # 停止心跳检测
        self._stop_heartbeat_check()

        # 关闭当前连接的客户端
        with self.client_lock:
            if self.current_client_socket:
                try:
                    self.current_client_socket.close()
                except Exception as e:
                    logging.error(f"❌ 关闭客户端连接失败: {e}")
                self.current_client_socket = None
                self.current_client_addr = None

        # 关闭服务器套接字（终止accept循环）
        if self.server_socket:
            try:
                self.server_socket.close()
            except Exception as e:
                logging.error(f"❌ 关闭服务器套接字失败: {e}")
            self.server_socket = None

        # 等待接收线程退出
        if self.accept_thread and self.accept_thread.is_alive():
            self.accept_thread.join(timeout=2.0)

        logging.info("🛑 多线程TCP服务器已完全停止")


# ---------------- 测试示例 ----------------
if __name__ == "__main__":
    # 1. 创建服务器实例
    server = TCPServer(
        host="0.0.0.0",
        port=8888,
        heartbeat_key="PING",
        heartbeat_interval=3,
        heartbeat_timeout=10
    )

    # 2. 注册事件回调
    @server.register_connected_event
    def on_connected(client_addr):
        print(f"\n✅ 客户端 {client_addr} 已连接")

    @server.register_disconnected_event
    def on_disconnected(client_addr):
        print(f"\n❌ 客户端 {client_addr} 已断开")

    @server.register_message_event
    def on_message(client_addr, message):
        print(f"\n📩 收到客户端 {client_addr} 消息: {message}")
        # 可选：回复消息
        # with server.client_lock:
        #     if server.current_client_socket:
        #         server.current_client_socket.send(f"已收到: {message}".encode("utf-8"))

    @server.register_heartbeat_lost_event
    def on_heartbeat_lost(client_addr):
        print(f"\n💔 客户端 {client_addr} 心跳丢失！")

    # 3. 启动服务器
    server.start()

    # 4. 保持主线程运行（示例：按回车停止）
    try:
        input("按回车键停止服务器...\n")
    finally:
        server.stop()
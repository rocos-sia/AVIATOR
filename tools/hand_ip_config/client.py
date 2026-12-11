"""RH56E2 byte-addressed IP configuration over Modbus TCP (standard library only).

See the bundled RH56E2 manual, printed pp. 26-28, and the existing HandLink
byte packing in third_party/RH56FTP/python/pendant/handlink.py.
"""

from dataclasses import dataclass
import ipaddress
import math
import socket
import struct
import time

DEFAULT_HOST = "192.168.11.210"
DEFAULT_PORT = 6000
IP_ADDRESS = 1700
SAVE_ADDRESS = 1005
SAVE_SETTLE_SECONDS = 1.2


class HandIPError(RuntimeError):
    pass


def ipv4(value, *, target=False):
    try:
        address = ipaddress.IPv4Address(str(value).strip())
    except ipaddress.AddressValueError as error:
        raise ValueError("请输入有效的 IPv4 地址，例如 192.168.11.210") from error
    if (address.is_unspecified or address.is_multicast or address.is_reserved
            or int(address) >> 24 == 0 or (target and address.is_loopback)):
        raise ValueError("请输入可分配给手部的单播 IPv4 地址")
    return str(address)


@dataclass(frozen=True)
class Endpoint:
    host: str = DEFAULT_HOST
    port: int = DEFAULT_PORT
    unit: int = 1
    timeout: float = 2.0

    def __post_init__(self):
        object.__setattr__(self, "host", ipv4(self.host))
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("TCP 端口须为 1–65535")
        if type(self.unit) is not int or not 0 <= self.unit <= 255:
            raise ValueError("单元 ID 须为 0–255")
        if not math.isfinite(self.timeout) or not 0.1 <= self.timeout <= 10:
            raise ValueError("通信超时须为 0.1–10 秒")


def ip_words(address):
    octets = ipaddress.IPv4Address(ipv4(address, target=True)).packed
    # Device address N is the LOW byte of a register; Modbus wire order is BE.
    return struct.unpack("<HH", octets)


class _Connection:
    """One bounded request at a time, no implicit retries of persistent writes."""

    def __init__(self, endpoint):
        self.endpoint = endpoint
        self.transaction = 0
        self.sock = None

    def __enter__(self):
        self.sock = socket.create_connection(
            (self.endpoint.host, self.endpoint.port), self.endpoint.timeout
        )
        return self

    def __exit__(self, *_):
        self.sock.close()

    def _receive(self, size, deadline):
        result = bytearray()
        while len(result) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("等待 Modbus 回复超时")
            self.sock.settimeout(remaining)
            data = self.sock.recv(size - len(result))
            if not data:
                raise ConnectionError("手部关闭了 TCP 连接")
            result.extend(data)
        return bytes(result)

    def _exchange(self, pdu):
        self.transaction = (self.transaction + 1) & 0xFFFF
        header = struct.pack(
            ">HHHB", self.transaction, 0, len(pdu) + 1, self.endpoint.unit
        )
        deadline = time.monotonic() + self.endpoint.timeout
        self.sock.settimeout(self.endpoint.timeout)
        self.sock.sendall(header + pdu)
        tid, protocol, length, unit = struct.unpack(
            ">HHHB", self._receive(7, deadline)
        )
        if (tid != self.transaction or protocol != 0 or unit != self.endpoint.unit
                or not 2 <= length <= 254):
            raise HandIPError("Modbus 回复头不匹配或长度非法")
        response = self._receive(length - 1, deadline)
        if response[0] == pdu[0] | 0x80:
            if len(response) != 2:
                raise HandIPError("Modbus 异常回复长度非法")
            raise HandIPError(f"设备拒绝请求：Modbus 异常码 0x{response[1]:02X}")
        if response[0] != pdu[0]:
            raise HandIPError("Modbus 回复功能码不匹配")
        return response

    def read_ip(self):
        # Four consecutive BYTES occupy two 16-bit registers, not four.
        response = self._exchange(struct.pack(">BHH", 3, IP_ADDRESS, 2))
        if len(response) != 6 or response[1] != 4:
            raise HandIPError("IP 寄存器回复长度错误（应为四字节）")
        words = struct.unpack(">HH", response[2:])
        address = str(ipaddress.IPv4Address(struct.pack("<HH", *words)))
        try:
            return ipv4(address, target=True)
        except ValueError as error:
            raise HandIPError(f"读到无效设备 IP {address}，请核对设备型号和协议") from error

    def _write(self, address, words):
        request = struct.pack(">BHHB", 0x10, address, len(words), 2 * len(words))
        request += struct.pack(">" + "H" * len(words), *words)
        response = self._exchange(request)
        if response != struct.pack(">BHH", 0x10, address, len(words)):
            raise HandIPError("Modbus 写入回复的地址或数量不匹配")

    def write_ip(self, address):
        self._write(IP_ADDRESS, ip_words(address))

    def save(self):
        # Match the existing HandLink.save_flash(): low byte 1, high byte 0.
        self._write(SAVE_ADDRESS, (1,))


def read_ip(endpoint):
    try:
        with _Connection(endpoint) as connection:
            return connection.read_ip()
    except (OSError, HandIPError) as error:
        raise HandIPError(
            f"读取 {endpoint.host}:{endpoint.port} 失败：{error}。"
            "请检查手部供电、网线及本机网卡地址/路由。"
        ) from error


def change_ip(endpoint, new_ip):
    """Read, write once, read back, save once; activation needs a power cycle.

    Returns the previously configured IP. An exception after a write means the
    result may be partial/unknown; never silently retry, roll back, or reboot.
    """
    new_ip = ipv4(new_ip, target=True)
    stage = "连接并读取原 IP"
    attempted = False
    try:
        with _Connection(endpoint) as connection:
            previous = connection.read_ip()
            # Write/save even if the register already matches: a prior save may
            # have failed, and an ordinary read cannot prove flash persistence.
            stage = "写入 IP"
            attempted = True
            connection.write_ip(new_ip)
            stage = "写入后回读"
            actual = connection.read_ip()
            if actual != new_ip:
                raise HandIPError(f"回读为 {actual}，期望 {new_ip}；未发送保存指令")
            stage = "保存到 Flash"
            connection.save()
            time.sleep(SAVE_SETTLE_SECONDS)
            stage = "保存后回读"
            actual = connection.read_ip()
            if actual != new_ip:
                raise HandIPError(f"回读为 {actual}，期望 {new_ip}")
            return previous
    except (OSError, HandIPError) as error:
        recovery = (
            f"已尝试写入，设备参数或保存状态可能已变化；未自动重试。"
            f"请先在原地址 {endpoint.host} 重新读取，若已重新上电则检查 {new_ip}。"
            if attempted else "尚未写入设备参数。"
        )
        raise HandIPError(f"{stage}失败：{error}。{recovery}") from error


def verify_ip(endpoint):
    actual = read_ip(endpoint)
    if actual != endpoint.host:
        raise HandIPError(
            f"已连接 {endpoint.host}，但设备 IP 寄存器为 {actual}，验证未通过"
        )
    return actual

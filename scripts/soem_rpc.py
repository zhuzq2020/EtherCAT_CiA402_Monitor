#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Shared Python client for the single-session SOEM RPC interface (`arm_maint rpc`)."""

import json
import os
import re
import shutil
import subprocess
from typing import Dict, List, Optional


DEFAULT_BIN = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build", "arm_maint"
)


def parse_slave(text: str) -> int:
    if not re.fullmatch(r"(?:[0-9]+|0[xX][0-9a-fA-F]+)", text):
        raise ValueError("从站必须为十进制或 0x 十六进制整数")
    slave = int(text, 16 if text.lower().startswith("0x") else 10)
    if not 1 <= slave <= 65535:
        raise ValueError("从站范围为 1..65535")
    return slave


def needs_sudo(binary_path: str) -> bool:
    if os.geteuid() == 0:
        return False
    getcap = shutil.which("getcap")
    if getcap:
        res = subprocess.run([getcap, binary_path], capture_output=True, text=True)
        if "cap_net_raw" in res.stdout:
            return False
    return True


class RpcError(RuntimeError):
    pass


class SoemRpc:
    """Context manager maintaining one open SOEM bus session via `arm_maint rpc`."""

    def __init__(self, iface: str, binary: str = DEFAULT_BIN):
        self.iface = iface
        self.binary = binary
        self.proc: Optional[subprocess.Popen] = None

    def __enter__(self) -> "SoemRpc":
        if not os.path.exists(self.binary):
            raise RpcError(f"未找到底层二进制程序: {self.binary}，请先运行 ./scripts/build.sh")
        cmd = []
        if needs_sudo(self.binary):
            cmd.append("sudo")
        cmd.extend([self.binary, "-i", self.iface, "rpc"])
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=None,
            text=True,
            bufsize=1,
        )
        try:
            assert self.proc.stdout is not None
            ready = self.proc.stdout.readline().strip()
            if not re.fullmatch(r"READY [0-9]+", ready):
                raise RpcError(f"RPC 会话启动失败: {ready or '无响应'}")
        except BaseException as exc:
            self._close(graceful=False)
            if isinstance(exc, ValueError):
                raise RpcError("RPC 握手解码失败") from exc
            raise
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self._close(graceful=True)

    def _close(self, *, graceful: bool) -> None:
        proc = self.proc
        if proc is None:
            return
        try:
            if graceful and proc.poll() is None and proc.stdin is not None:
                try:
                    proc.stdin.write("quit\n")
                    proc.stdin.flush()
                    proc.wait(timeout=5)
                except (OSError, subprocess.TimeoutExpired):
                    pass
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        finally:
            self.proc = None
            for stream in (proc.stdin, proc.stdout):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass

    def _call(self, command: str) -> str:
        if self.proc is None or self.proc.stdin is None or self.proc.stdout is None:
            raise RpcError("RPC 会话未启动")
        self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()
        reply = self.proc.stdout.readline()
        if not reply:
            raise RpcError("RPC 子进程意外退出")
        reply = reply.rstrip("\r\n")
        if reply == "OK":
            return ""
        if reply.startswith("OK "):
            return reply[3:]
        if reply.startswith("ERR "):
            raise RpcError(reply[4:])
        raise RpcError(f"协议响应异常: {reply}")

    def _decode(self, command, decoder):
        try:
            return decoder(self._call(command))
        except ValueError as exc:
            raise RpcError(f"RPC 响应解码失败 ({command}): {exc}") from exc

    def slaves(self) -> List[Dict]:
        return self._decode("slaves", json.loads)

    def read_sdo(self, slave: int, index: int, subindex: int = 0, timeout_us: Optional[int] = None) -> bytes:
        cmd = f"read-sdo {slave} 0x{index:04x} 0x{subindex:02x}"
        if timeout_us is not None:
            cmd += f" {timeout_us}"
        return self._decode(cmd, bytes.fromhex)

    def write_sdo(
        self,
        slave: int,
        index: int,
        subindex: int,
        data: bytes,
        ca: bool = False,
        timeout_us: Optional[int] = None,
    ) -> None:
        cmd = f"write-sdo {slave} 0x{index:04x} 0x{subindex:02x} {1 if ca else 0} {data.hex()}"
        if timeout_us is not None:
            cmd += f" {timeout_us}"
        self._call(cmd)

    def read_sdo_int(
        self, slave: int, index: int, subindex: int = 0, signed: bool = False,
        *, width: Optional[int] = None,
    ) -> int:
        raw = self.read_sdo(slave, index, subindex)
        if width is not None and len(raw) != width:
            raise RpcError(
                f"从站 {slave} 0x{index:04x}:{subindex:02x} 返回 {len(raw)} 字节，预期 {width} 字节"
            )
        return int.from_bytes(raw, "little", signed=signed)

    def read_esc(self, slave: int, reg: int, size: int) -> bytes:
        return self._decode(f"read-esc {slave} 0x{reg:04x} {size}", bytes.fromhex)

    def write_esc(self, slave: int, reg: int, data: bytes) -> None:
        self._call(f"write-esc {slave} 0x{reg:04x} {data.hex()}")

    def eeprom_acquire(self, slave: int) -> Dict:
        return self._decode(f"eeprom-acquire {slave}", json.loads)

    def eeprom_restore(self, slave: int) -> None:
        self._call(f"eeprom-restore {slave}")

    def eeprom_read_words(self, slave: int, start_word: int, count: int) -> List[int]:
        raw = self._decode(f"eeprom-read {slave} {start_word} {count}", bytes.fromhex)
        if len(raw) != 2 * count:
            raise RpcError(f"EEPROM 读取返回 {len(raw)} 字节，预期 {2 * count} 字节")
        return [int.from_bytes(raw[i : i + 2], "little") for i in range(0, len(raw), 2)]

    def eeprom_write_header(self, slave: int, words_8: List[int]) -> None:
        if len(words_8) != 8:
            raise ValueError("配置区必须正好包含 8 个 16-bit words")
        payload = b"".join(int(w).to_bytes(2, "little") for w in words_8)
        self._call(f"eeprom-write-header {slave} {payload.hex()}")

    # Real-time PDO motion session primitives
    def motion_open(self, axes_csv: str = "") -> List[int]:
        cmd = f"motion-open {axes_csv}".strip()
        return self._decode(cmd, json.loads)

    def motion_move(self, move_ms: int, target_degs: List[float]) -> None:
        deg_csv = ",".join(f"{d:.6f}" for d in target_degs)
        self._call(f"motion-move {int(move_ms)} {deg_csv}")

    def motion_hold(self, hold_ms: int) -> None:
        self._call(f"motion-hold {int(hold_ms)}")

    def motion_status(self) -> Dict:
        return self._decode("motion-status", json.loads)

    def motion_close(self) -> None:
        self._call("motion-close")

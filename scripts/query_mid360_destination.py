#!/usr/bin/env python3
"""Read the MID-360 point-cloud and IMU destinations without changing them."""

import argparse
import binascii
import socket
import struct
import sys
import zlib


CMD_INQUIRE = 0x0101
POINT_KEY = 0x0006
IMU_KEY = 0x0007
SEQ = 0x12345678


def make_request():
    payload = struct.pack('<HHHH', 2, 0, POINT_KEY, IMU_KEY)
    header = struct.pack('<BBHIHBB6s', 0xAA, 0, 24 + len(payload),
                         SEQ, CMD_INQUIRE, 0, 0, b'\0' * 6)
    crc16 = binascii.crc_hqx(header, 0xFFFF)
    crc32 = zlib.crc32(payload)
    return header + struct.pack('<HI', crc16, crc32) + payload


def parse_response(packet):
    if len(packet) < 27 or packet[0:2] != b'\xAA\x00':
        raise ValueError('应答帧格式不正确')
    if struct.unpack_from('<H', packet, 2)[0] != len(packet):
        raise ValueError('应答帧长度不正确')
    if struct.unpack_from('<I', packet, 4)[0] != SEQ:
        raise ValueError('应答序号不匹配')
    if struct.unpack_from('<H', packet, 8)[0] != CMD_INQUIRE or packet[10] != 1:
        raise ValueError('收到的不是参数查询应答')
    if binascii.crc_hqx(packet[:18], 0xFFFF) != struct.unpack_from('<H', packet, 18)[0]:
        raise ValueError('应答帧头校验失败')
    if zlib.crc32(packet[24:]) != struct.unpack_from('<I', packet, 20)[0]:
        raise ValueError('应答数据校验失败')

    data = packet[24:]
    if data[0] != 0:
        raise ValueError(f'雷达拒绝查询，返回码 0x{data[0]:02x}')
    count = struct.unpack_from('<H', data, 1)[0]
    offset = 3
    results = {}
    for _ in range(count):
        if offset + 4 > len(data):
            raise ValueError('参数列表不完整')
        key, size = struct.unpack_from('<HH', data, offset)
        offset += 4
        if offset + size > len(data):
            raise ValueError('参数值不完整')
        value = data[offset:offset + size]
        offset += size
        if key in (POINT_KEY, IMU_KEY):
            if size != 8:
                raise ValueError(f'参数 0x{key:04x} 长度不是 8 字节')
            ip = '.'.join(str(byte) for byte in value[:4])
            dst_port, src_port = struct.unpack_from('<HH', value, 4)
            results[key] = (ip, dst_port, src_port)
    return results


def main():
    parser = argparse.ArgumentParser(description='只读查询 MID-360 当前点云和 IMU 接收地址')
    parser.add_argument('--host-ip', default='192.168.123.222', help='电脑有线网卡 IP')
    parser.add_argument('--lidar-ip', default='192.168.123.120', help='MID-360 IP')
    parser.add_argument('--cmd-port', type=int, default=56100, help='MID-360 控制端口')
    args = parser.parse_args()

    request = make_request()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.host_ip, 0))
        sock.settimeout(2)
        for attempt in range(3):
            sock.sendto(request, (args.lidar_ip, args.cmd_port))
            try:
                while True:
                    packet, sender = sock.recvfrom(1400)
                    if sender[0] != args.lidar_ip:
                        continue
                    try:
                        results = parse_response(packet)
                    except ValueError as exc:
                        if '应答序号不匹配' in str(exc):
                            continue
                        raise
                    for key, label in ((POINT_KEY, '点云'), (IMU_KEY, 'IMU')):
                        if key in results:
                            ip, dst_port, src_port = results[key]
                            print(f'{label}接收地址: {ip}:{dst_port} （雷达源端口 {src_port}）')
                        else:
                            print(f'{label}接收地址: 查询结果中未返回')
                    return 0
            except socket.timeout:
                print(f'等待雷达应答超时，重试 {attempt + 1}/3', file=sys.stderr)
    print('没有收到控制端口应答；这不能说明雷达没有发送点云。', file=sys.stderr)
    return 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError) as exc:
        print(f'查询失败: {exc}', file=sys.stderr)
        sys.exit(1)

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线自测：不需要 Go2、不需要 DDS，只验证解析与小逻辑。

运行：
    python3 test_offline.py
"""

# 使用标准库构造测试帧，无需启动 DDS。
import struct
import sys

# 直接调用实验五脚本中的解析函数，避免另写测试实现。
import lab5 as g

# 模拟点字段描述，只保留解析所需的信息。
class _Field:
    def __init__(self, name, offset, datatype):
        # 字段名用于识别坐标轴。
        self.name = name
        # 偏移量从当前点的首字节算起。
        self.offset = offset
        # 类型编号决定每个数值的解包方式。
        self.datatype = datatype
        # 每个坐标字段只含一个标量。
        self.count = 1

# 用空对象承载模拟帧，测试时逐项赋值。
class _Cloud:
    pass

# 正常用例验证两个连续点的读取顺序。
def test_parse_cloud():
    # 小端格式下，每个点由三个四字节浮点数组成。
    # 第二个点紧随第一个点，可检查跨点寻址。
    data = struct.pack("<fff", 1.0, 2.0, 3.0) + struct.pack("<fff", 4.0, 5.0, 6.0)
    msg = _Cloud()
    # 坐标分别位于第 0、4、8 字节，类型 7 为 float32。
    msg.fields = [_Field("x", 0, 7), _Field("y", 4, 7), _Field("z", 8, 7)]
    # 下一点的起始位置相隔 12 字节。
    msg.point_step = 12
    # 用一行两列表示两个点。
    msg.width, msg.height = 2, 1
    # 消息声明的字节序应与打包方式一致。
    msg.is_bigendian = False
    # 转换为字节整数列表，模拟消息中的数据序列。
    msg.data = list(data)

    # 不指定抽样目标，两个点都应被保留。
    pts = g.parse_cloud(msg)
    # 同时检查坐标值、轴顺序和点的数量。
    assert pts == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)], pts

# 异常用例验证缺少坐标字段时的返回约定。
def test_parse_cloud_missing_fields():
    msg = _Cloud()
    # 刻意省略 y，但保留 x 和 z。
    msg.fields = [_Field("x", 0, 7), _Field("y", 4, 7)]
    msg.point_step = 12
    msg.width, msg.height = 1, 1
    msg.is_bigendian = False
    # 提供完整长度的缓冲区，排除数据截断的影响。
    msg.data = [0] * 12
    # 缺少字段应返回空列表，不能自行补成原点。
    assert g.parse_cloud(msg) == []

def main():
    # 按名称收集用例，排序后保证输出顺序稳定。
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in tests:
        # 断言失败会中断程序，便于定位未通过的用例。
        fn()
        print("[OK] %s" % fn.__name__)
    # 全部用例执行完毕才打印总数。
    print("全部离线测试通过（%d 项）" % len(tests))

# 作为模块导入时不自动运行测试。
if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""电源指示灯控制测试。

核心回归点只有一个：**写 0x1601 时必须只改掩码 0x0B 内的位，高位原样保留**。

0x1601 的高 4 位由 EC 固件自己的亮度/呼吸状态机持续刷新（实测在
0x54 / 0x74 / 0xD4 / 0xF4 之间跳动）。早期为了「设颜色」整字节写臆造值
（0x56 / 0x16 / 0x46 / 0x00 / 0xF6），在真机上把设备写死过一次。
下面的用例就是把这根红线钉住。
"""

import os
import sys
import unittest

def _project_root():
    import os as _os
    here = _os.path.dirname(_os.path.abspath(__file__))
    p = _os.path.abspath(_os.path.join(here, ".."))
    if _os.path.exists(_os.path.join(p, "manifest")):
        return p
    return _os.path.abspath(_os.path.join(here, "..", "g2fan"))

PROJECT_ROOT = _project_root()
sys.path.insert(0, os.path.join(PROJECT_ROOT, "app", "server"))

from g2fan import ec  # noqa: E402


class MemoryEC(ec.G2EC):
    """在内存里模拟 0x1601 / 0x2F2，不触碰任何真实端口。"""

    def __init__(self, ctrl=0xD6, enable=0x00):
        super().__init__(port_path="/dev/null")
        self.fd = 0                      # 避免真去 open 设备
        self.regs = {ec.REG_LED_CONTROL: ctrl, ec.REG_LED_ENABLE: enable}
        self.writes = []

    def ec_write(self, addr, value):
        self.regs[addr] = value & 0xFF
        self.writes.append((addr, value & 0xFF))

    def ec_read(self, addr):
        return self.regs.get(addr, 0xFF)


def high_bits(value):
    """掩码之外的位（EC 固件自管的亮度/呼吸状态）。"""
    return value & ~ec.LED_MASK & 0xFF


class TestLedMaskPreservation(unittest.TestCase):
    """高位必须原样保留 —— 这是安全底线。"""

    def test_off_keeps_high_bits(self):
        # 0xD4 = 1101 0100：高位 0xD0 是固件的，低位 bit2 也在掩码外
        dev = MemoryEC(ctrl=0xD4, enable=0x00)
        dev.apply_led("off")
        after = dev.regs[ec.REG_LED_CONTROL]
        self.assertEqual(high_bits(after), high_bits(0xD4))
        self.assertEqual(after & ec.LED_MASK, 0x00)

    def test_on_keeps_high_bits(self):
        dev = MemoryEC(ctrl=0x54, enable=0x00)
        dev.apply_led("on")
        after = dev.regs[ec.REG_LED_CONTROL]
        self.assertEqual(high_bits(after), high_bits(0x54))
        self.assertEqual(after & ec.LED_BIT_ON, ec.LED_BIT_ON)

    def test_follow_keeps_high_bits(self):
        dev = MemoryEC(ctrl=0x74, enable=0xAA)
        dev.apply_led("follow")
        after = dev.regs[ec.REG_LED_CONTROL]
        self.assertEqual(high_bits(after), high_bits(0x74))

    def test_never_writes_outside_touched_registers(self):
        """只允许写 0x1601 与 0x2F2，绝不碰 0x1600 / 0x1602 等相邻寄存器。"""
        dev = MemoryEC(ctrl=0xD6, enable=0x00)
        dev.apply_led("off")
        touched = {addr for addr, _ in dev.writes}
        self.assertEqual(touched, {ec.REG_LED_CONTROL, ec.REG_LED_ENABLE})


class TestLedModes(unittest.TestCase):
    def test_off_takes_over_and_clears_bit1(self):
        dev = MemoryEC(ctrl=0xD6, enable=0x00)
        note = dev.apply_led("off")
        self.assertEqual(dev.regs[ec.REG_LED_ENABLE], ec.LED_ENABLE_VALUE)
        self.assertEqual(dev.regs[ec.REG_LED_CONTROL] & ec.LED_BIT_ON, 0)
        self.assertIn("熄灭", note)

    def test_on_takes_over_and_sets_bit1(self):
        dev = MemoryEC(ctrl=0xD4, enable=0x00)
        note = dev.apply_led("on")
        self.assertEqual(dev.regs[ec.REG_LED_ENABLE], ec.LED_ENABLE_VALUE)
        self.assertEqual(dev.regs[ec.REG_LED_CONTROL] & ec.LED_BIT_ON, ec.LED_BIT_ON)
        self.assertIn("点亮", note)

    def test_follow_releases_enable(self):
        dev = MemoryEC(ctrl=0xD4, enable=0xAA)
        dev.apply_led("follow")
        self.assertEqual(dev.regs[ec.REG_LED_ENABLE], ec.LED_ENABLE_RELEASE)
        self.assertEqual(dev.regs[ec.REG_LED_CONTROL] & ec.LED_BIT_ON, ec.LED_BIT_ON)

    def test_follow_is_noop_when_firmware_already_in_charge(self):
        """固件自管且灯亮着时不该产生任何写入，避免无谓地动 EC。"""
        dev = MemoryEC(ctrl=0x76, enable=0x00)
        dev.apply_led("follow")
        self.assertEqual(dev.writes, [])

    def test_unknown_mode_raises(self):
        dev = MemoryEC()
        with self.assertRaises(ValueError):
            dev.apply_led("blink")

    def test_off_then_on_roundtrip(self):
        dev = MemoryEC(ctrl=0xD6, enable=0x00)
        dev.apply_led("off")
        dev.apply_led("on")
        self.assertEqual(dev.regs[ec.REG_LED_CONTROL] & ec.LED_MASK, ec.LED_BIT_ON)


class TestLedState(unittest.TestCase):
    def test_state_reports_lit_and_takeover(self):
        dev = MemoryEC(ctrl=0xD6, enable=0xAA)
        st = dev.led_state()
        self.assertTrue(st["available"])
        self.assertTrue(st["lit"])
        self.assertTrue(st["taken_over"])
        self.assertEqual(st["control_hex"], "0xD6")

    def test_state_reports_unlit_when_bit1_clear(self):
        dev = MemoryEC(ctrl=0x54, enable=0xAA)
        st = dev.led_state()
        self.assertFalse(st["lit"])
        self.assertTrue(st["taken_over"])

    def test_state_unavailable_when_read_fails(self):
        class Broken(MemoryEC):
            def ec_read(self, addr):
                raise ec.ECError("端口故障")

        self.assertFalse(Broken().led_state()["available"])


if __name__ == "__main__":
    unittest.main()

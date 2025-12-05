# TMC2240 configuration
#
# Copyright (C) 2018-2023  Kevin O'Connor <kevin@koconnor.net>
# Copyright (C) 2023  Alex Voinea <voinea.dragos.alexandru@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math


class TMC2240_Driver:

    Registers = {
        "GCONF":            0x00,
        "GSTAT":            0x01,
        "IFCNT":            0x02,
        "NODECONF":         0x03,
        "IOIN":             0x04,
        "DRV_CONF":         0x0A,
        "GLOBALSCALER":     0x0B,
        "IHOLD_IRUN":       0x10,
        "TPOWERDOWN":       0x11,
        "TSTEP":            0x12,
        "TPWMTHRS":         0x13,
        "TCOOLTHRS":        0x14,
        "THIGH":            0x15,
        "DIRECT_MODE":      0x2D,
        "ENCMODE":          0x38,
        "X_ENC":            0x39,
        "ENC_CONST":        0x3A,
        "ENC_STATUS":       0x3B,
        "ENC_LATCH":        0x3C,
        "ADC_VSUPPLY_AIN":  0x50,
        "ADC_TEMP":         0x51,
        "OTW_OV_VTH":       0x52,
        "MSLUT0":           0x60,
        "MSLUT1":           0x61,
        "MSLUT2":           0x62,
        "MSLUT3":           0x63,
        "MSLUT4":           0x64,
        "MSLUT5":           0x65,
        "MSLUT6":           0x66,
        "MSLUT7":           0x67,
        "MSLUTSEL":         0x68,
        "MSLUTSTART":       0x69,
        "MSCNT":            0x6A,
        "MSCURACT":         0x6B,
        "CHOPCONF":         0x6C,
        "COOLCONF":         0x6D,
        "DRV_STATUS":       0x6F,
        "PWMCONF":          0x70,
        "PWM_SCALE":        0x71,
        "PWM_AUTO":         0x72,
        "SG4_THRS":         0x74,
        "SG4_RESULT":       0x75,
        "SG4_IND":          0x76,
    }

    ReadRegisters = [
        "GCONF", "GSTAT", "IOIN", "DRV_CONF", "GLOBALSCALER", "IHOLD_IRUN",
        "TPOWERDOWN", "TSTEP", "TPWMTHRS", "TCOOLTHRS", "THIGH", "ADC_VSUPPLY_AIN",
        "ADC_TEMP", "OTW_OV_VTH", "MSCNT", "MSCURACT", "CHOPCONF", "COOLCONF",
        "DRV_STATUS", "PWMCONF", "PWM_SCALE", "PWM_AUTO", "SG4_THRS", "SG4_RESULT",
        "SG4_IND"
    ]

    Fields = {}
    Fields["COOLCONF"] = {
        "semin":                    0x0F << 0,
        "seup":                     0x03 << 5,
        "semax":                    0x0F << 8,
        "sedn":                     0x03 << 13,
        "seimin":                   0x01 << 15,
        "sgt":                      0x7F << 16,
        "sfilt":                    0x01 << 24
    }
    Fields["CHOPCONF"] = {
        "toff":                     0x0F << 0,
        "hstrt":                    0x07 << 4,
        "hend":                     0x0F << 7,
        "fd3":                      0x01 << 11,
        "disfdcc":                  0x01 << 12,
        "chm":                      0x01 << 14,
        "tbl":                      0x03 << 15,
        "vhighfs":                  0x01 << 18,
        "vhighchm":                 0x01 << 19,
        "tpfd":                     0x0F << 20, # midrange resonances
        "mres":                     0x0F << 24,
        "intpol":                   0x01 << 28,
        "dedge":                    0x01 << 29,
        "diss2g":                   0x01 << 30,
        "diss2vs":                  0x01 << 31
    }
    Fields["DRV_STATUS"] = {
        "sg_result":                0x3FF << 0,
        "s2vsa":                    0x01 << 12,
        "s2vsb":                    0x01 << 13,
        "stealth":                  0x01 << 14,
        "fsactive":                 0x01 << 15,
        "cs_actual":                0x1F << 16,
        "stallguard":               0x01 << 24,
        "ot":                       0x01 << 25,
        "otpw":                     0x01 << 26,
        "s2ga":                     0x01 << 27,
        "s2gb":                     0x01 << 28,
        "ola":                      0x01 << 29,
        "olb":                      0x01 << 30,
        "stst":                     0x01 << 31
    }
    Fields["GCONF"] = {
        "faststandstill":           0x01 << 1,
        "en_pwm_mode":              0x01 << 2,
        "multistep_filt":           0x01 << 3,
        "shaft":                    0x01 << 4,
        "diag0_error":              0x01 << 5,
        "diag0_otpw":               0x01 << 6,
        "diag0_stall":              0x01 << 7,
        "diag1_stall":              0x01 << 8,
        "diag1_index":              0x01 << 9,
        "diag1_onstate":            0x01 << 10,
        "diag0_pushpull":           0x01 << 12,
        "diag1_pushpull":           0x01 << 13,
        "small_hysteresis":         0x01 << 14,
        "stop_enable":              0x01 << 15,
        "direct_mode":              0x01 << 16
    }
    Fields["GSTAT"] = {
        "reset":                    0x01 << 0,
        "drv_err":                  0x01 << 1,
        "uv_cp":                    0x01 << 2,
        "register_reset":           0x01 << 3,
        "vm_uvlo":                  0x01 << 4
    }
    Fields["GLOBALSCALER"] = {
        "globalscaler":             0xFF << 0
    }
    Fields["IHOLD_IRUN"] = {
        "ihold":                    0x1F << 0,
        "irun":                     0x1F << 8,
        "iholddelay":               0x0F << 16,
        "irundelay":                0x0F << 24
    }
    Fields["IOIN"] = {
        "step":                     0x01 << 0,
        "dir":                      0x01 << 1,
        "encb":                     0x01 << 2,
        "enca":                     0x01 << 3,
        "drv_enn":                  0x01 << 4,
        "encn":                     0x01 << 5,
        "uart_en":                  0x01 << 6,
        "comp_a":                   0x01 << 8,
        "comp_b":                   0x01 << 9,
        "comp_a1_a2":               0x01 << 10,
        "comp_b1_b2":               0x01 << 11,
        "output":                   0x01 << 12,
        "ext_res_det":              0x01 << 13,
        "ext_clk":                  0x01 << 14,
        "adc_err":                  0x01 << 15,
        "silicon_rv":               0x07 << 16,
        "version":                  0xFF << 24
    }
    Fields["MSLUT0"] = { "mslut0": 0xffffffff }
    Fields["MSLUT1"] = { "mslut1": 0xffffffff }
    Fields["MSLUT2"] = { "mslut2": 0xffffffff }
    Fields["MSLUT3"] = { "mslut3": 0xffffffff }
    Fields["MSLUT4"] = { "mslut4": 0xffffffff }
    Fields["MSLUT5"] = { "mslut5": 0xffffffff }
    Fields["MSLUT6"] = { "mslut6": 0xffffffff }
    Fields["MSLUT7"] = { "mslut7": 0xffffffff }
    Fields["MSLUTSEL"] = {
        "x3":                       0xFF << 24,
        "x2":                       0xFF << 16,
        "x1":                       0xFF << 8,
        "w3":                       0x03 << 6,
        "w2":                       0x03 << 4,
        "w1":                       0x03 << 2,
        "w0":                       0x03 << 0,
    }
    Fields["MSLUTSTART"] = {
        "start_sin":                0xFF << 0,
        "start_sin90":              0xFF << 16,
        "offset_sin90":             0xFF << 24,
    }
    Fields["MSCNT"] = {
        "mscnt":                    0x3ff << 0
    }
    Fields["MSCURACT"] = {
        "cur_a":                    0x1ff << 0,
        "cur_b":                    0x1ff << 16
    }
    Fields["PWM_AUTO"] = {
        "pwm_ofs_auto":             0xff << 0,
        "pwm_grad_auto":            0xff << 16
    }
    Fields["PWMCONF"] = {
        "pwm_ofs":                  0xFF << 0,
        "pwm_grad":                 0xFF << 8,
        "pwm_freq":                 0x03 << 16,
        "pwm_autoscale":            0x01 << 18,
        "pwm_autograd":             0x01 << 19,
        "freewheel":                0x03 << 20,
        "pwm_meas_sd_enable":       0x01 << 22,
        "pwm_dis_reg_stst":         0x01 << 23,
        "pwm_reg":                  0x0F << 24,
        "pwm_lim":                  0x0F << 28
    }
    Fields["PWM_SCALE"] = {
        "pwm_scale_sum":            0x3ff << 0,
        "pwm_scale_auto":           0x1ff << 16
    }
    Fields["TPOWERDOWN"] = {
        "tpowerdown":               0xff << 0
    }
    Fields["TPWMTHRS"] = {
        "tpwmthrs":                 0xfffff << 0
    }
    Fields["TCOOLTHRS"] = {
        "tcoolthrs":                0xfffff << 0
    }
    Fields["TSTEP"] = {
        "tstep":                    0xfffff << 0
    }
    Fields["THIGH"] = {
        "thigh":                    0xfffff << 0
    }
    Fields["DRV_CONF"] = {
        "current_range":            0x03 << 0,
        "slope_control":            0x03 << 4
    }
    Fields["ADC_VSUPPLY_AIN"] = {
        "adc_vsupply":              0x1fff << 0,
        "adc_ain":                  0x1fff << 16
    }
    Fields["ADC_TEMP"] = {
        "adc_temp":                 0x1fff << 0
    }
    Fields["OTW_OV_VTH"] = {
        "overvoltage_vth":          0x1fff << 0,
        "overtempprewarning_vth":   0x1fff << 16
    }
    Fields["SG4_THRS"] = {
        "sg4_thrs":                 0xFF << 0,
        "sg4_filt_en":              0x01 << 8,
        "sg4_angle_offset":         0x01 << 9
    }
    Fields["SG4_RESULT"] = {
        "sg4_result":               0x3FF << 0
    }
    Fields["SG4_IND"] = {
        "sg4_ind_0":                0xFF << 0,
        "sg4_ind_1":                0xFF << 8,
        "sg4_ind_2":                0xFF << 16,
        "sg4_ind_3":                0xFF << 24
    }


    SignedFields = ["cur_a", "cur_b", "sgt", "pwm_scale_auto", "offset_sin90"]

    FieldFormatters = dict()
    FieldFormatters.update({
        "s2vsa":            (lambda v: "1(ShortToSupply_A!)" if v else ""),
        "s2vsb":            (lambda v: "1(ShortToSupply_B!)" if v else ""),
        "adc_temp":         (lambda v: "0x%04x(%.1fC)" % (v, ((v - 2038) / 7.7))),
        "adc_vsupply":      (lambda v: "0x%04x(%.3fV)" % (v, v * 0.009732)),
        "adc_ain":          (lambda v: "0x%04x(%.3fmV)" % (v, v * 0.3052)),
        "overvoltage_vth":  (lambda v: "0x%04x(%.3fV)" % (v, v * 0.009732)),
        "overtempprewarning_vth": (lambda v:
                                   "0x%04x(%.1fC)" % (v, ((v - 2038) / 7.7))),
    })


    def __init__(self,oid, rref=12000.0):
        self.oid = oid
        # 初始化寄存器存储
        self.registers = self._get_default_registers()
        # 电流配置参数
        self.rref = rref  # 参考电阻（Ω）
        self.max_current = self._get_ifs_rms()  # 最大RMS电流
        self.req_hold_current = self.max_current * 0.7  # 默保持电流为运行电流70%

    def _get_default_registers(self):
        """返回默认寄存器配置"""
        return {
           "GCONF": 0x0000000C,
            "DRV_CONF": 0x00000000,
            "GLOBALSCALER": 0x000000A0,
            "IHOLD_IRUN": 0x04061F1F,
            "TPOWERDOWN": 0x0000000A,
            "TPWMTHRS": 0x000FFFFF,
            "TCOOLTHRS": 0x000BBB77,
            "THIGH": 0x00049295,
            "CHOPCONF": 0x34410153,
            "COOLCONF": 0x00000000,
            "PWMCONF": 0xC40C001D,
            "SG4_THRS": 0x00000200,
            "MSLUT0": 0xAAAAAB55,
            "MSLUT1": 0x4A9554AA,
            "MSLUT2": 0x24492929,
            "MSLUT3": 0x10104222,
            "MSLUT4": 0xFBFFFFFF,
            "MSLUT5": 0xB5BB777D,
            "MSLUT6": 0x49295556,
            "MSLUT7": 0x00404222,
            "MSLUTSEL": 0xFFFF8056,
            "MSLUTSTART": 0x00F70000
        }

    def _get_ifs_rms(self, current_range=0):
        """计算满量程RMS电流"""
        KIFS = [11.75, 24, 36, 36]  # 对应current_range 0-3
        return (KIFS[current_range] / self.rref) / (2 ** 0.5)

    def _calc_current_range(self, current):
        """计算电流范围"""
        for cr in range(4):
            if current <= self._get_ifs_rms(cr):
                return cr
        return 3

    def _calc_globalscaler(self, current):
        """计算全局电流缩放因子"""
        ifs_rms = self._get_ifs_rms()
        gscaler = int((current * 256.0) / ifs_rms + 0.5)
        return max(32, min(255, gscaler)) if gscaler != 0 else 256

    def _calc_current_bits(self, current, globalscaler):
        """计算电流控制位"""
        ifs_rms = self._get_ifs_rms()
        gscaler = globalscaler if globalscaler != 0 else 256
        cs = int((current * 256.0 * 32.0) / (gscaler * ifs_rms) - 0.5)
        return max(0, min(31, cs))

    def _generate_spi_data(self, reg_name, value, is_write=True):
        """生成40位SPI数据（写/读）"""
        reg_addr = self.Registers.get(reg_name, 0x00)
        # 写操作：地址最高位为1；读操作：地址最高位为0
        addr_byte = (reg_addr | 0x80) if is_write else reg_addr
        # 40位数据 = 8位地址 + 32位数据
        spi_data = (addr_byte << 32) | (value & 0xFFFFFFFF)
        # 转换为16进制字符串（10位16进制数）
        return f"{spi_data:010X}"

    def print_spi_data(self, reg_name, value, is_write=True):
        """打印40位SPI数据"""
        spi_hex = self._generate_spi_data(reg_name, value, is_write)
        op = "WRITE" if is_write else "READ0"

        print(f"spi_send oid={self.oid} data={spi_hex}")
    def get_register(self, reg_name):
        """获取寄存器当前值"""
        if reg_name not in self.Registers:
            raise ValueError(f"Unknown register: {reg_name}")
        # 模拟读操作，打印SPI读数据
        current_val = self.registers.get(reg_name, 0)
        # self.print_spi_data(reg_name, current_val, is_write=False)
        return current_val

    def set_register(self, reg_name, value):
        """直接设置寄存器32位值"""
        if reg_name not in self.Registers:
            raise ValueError(f"Unknown register: {reg_name}")
        # 限制值为32位
        value &= 0xFFFFFFFF
        self.registers[reg_name] = value
        # 打印SPI写数据
        self.print_spi_data(reg_name, value, is_write=True)

    def set_field(self, reg_name, field_name, field_value):
        """设置寄存器特定字段值"""
        if reg_name not in self.Fields:
            raise ValueError(f"Register {reg_name} has no fields")
        field_info = self.Fields[reg_name]
        if field_name not in field_info:
            raise ValueError(f"Field {field_name} not in {reg_name}")
        
        # 计算新值（清空字段位 + 写入新值）
        mask = field_info[field_name]
        reg_value = self.get_register(reg_name)
        shift = (mask & -mask).bit_length() - 1  # 计算移位位数
        new_reg_value = (reg_value & ~mask) | ((field_value << shift) & mask)
        
        self.set_register(reg_name, new_reg_value)
        return new_reg_value

    def set_current(self, run_current, hold_current=None):
        """调整运行电流和保持电流"""
        print(f"TMC2240 Current Set - Run: {run_current:.2f}A, Hold: {hold_current:.2f}A")
        # 验证电流范围
        max_cur = self.max_current
        run_current = max(0.0, min(run_current, max_cur))
        hold_current = hold_current or min(run_current * 0.7, max_cur)
        hold_current = max(0.0, min(hold_current, run_current))
        
        # 计算电流配置参数
        current_range = self._calc_current_range(run_current)
        gscaler = self._calc_globalscaler(run_current)
        irun = self._calc_current_bits(run_current, gscaler)
        ihold = self._calc_current_bits(hold_current, gscaler)
        
        # 更新寄存器
        self.set_field("DRV_CONF", "current_range", current_range)
        self.set_field("GLOBALSCALER", "globalscaler", gscaler)
        self.set_field("IHOLD_IRUN", "irun", irun)
        self.set_field("IHOLD_IRUN", "ihold", ihold)
        
        self.req_hold_current = hold_current
     

    def init(self):
        """初始化驱动器（加载默认配置）"""
        print("TMC2240 Initializing...")
        for reg_name, default_val in self._get_default_registers().items():
            self.set_register(reg_name, default_val)
        print("TMC2240 Initialization Complete")

    def get_status(self):
        """获取当前状态"""
        return {
            "registers": {k: f"0x{v:08X}" for k, v in self.registers.items()},
            "max_current": f"{self.max_current:.2f}A",
            "hold_current": f"{self.req_hold_current:.2f}A"
        }


# --------------------------
if __name__ == "__main__":
    # 1. 创建TMC2240 5字节打印实例（RREF=12kΩ）
    tmc2240 = TMC2240_Driver(oid=0,rref=12000.0)

    # 2. 执行初始化，打印所有寄存器的5字节结果
    tmc2240.init()

    # 3. 设置电流（运行电流1.5A，保持电流0.8A），打印5字节结果
    tmc2240.set_current(run_current=0.65, hold_current=0.35)

    # 4. 再次设置电流（运行电流2.0A，保持电流1.0A），打印5字节结果
    tmc2240.set_current(run_current=0.5, hold_current=0.2)
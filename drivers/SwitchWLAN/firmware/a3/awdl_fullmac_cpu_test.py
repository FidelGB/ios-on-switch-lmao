import unittest

from drivers.SwitchWLAN.firmware.a3 import control_cpu_test as switch_control


class AwdlFullmacCPU(switch_control.ControlCPU):
    switch_image = 'awdl_fullmac_cpu'
    switch_cases = 22
    switch_timeout = 2.0


if __name__ == '__main__':
    unittest.main()

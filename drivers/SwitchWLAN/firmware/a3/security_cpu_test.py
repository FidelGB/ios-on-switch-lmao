import unittest

from drivers.SwitchWLAN.firmware.a3 import control_cpu_test as switch_control


class SecurityCPU(switch_control.ControlCPU):
    switch_image = 'security_cpu'
    switch_cases = 8


if __name__ == '__main__':
    unittest.main()

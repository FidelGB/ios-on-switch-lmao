import unittest

from drivers.SwitchWLAN.firmware.a3 import control_cpu_test as switch_control


class MfpCPU(switch_control.ControlCPU):
    switch_image = 'mfp_cpu'
    switch_cases = 4


if __name__ == '__main__':
    unittest.main()

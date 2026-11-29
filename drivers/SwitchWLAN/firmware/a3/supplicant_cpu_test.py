import unittest

from drivers.SwitchWLAN.firmware.a3 import control_cpu_test as switch_control


class SupplicantCPU(switch_control.ControlCPU):
    switch_image = 'supplicant_cpu'
    switch_cases = 8


if __name__ == '__main__':
    unittest.main()

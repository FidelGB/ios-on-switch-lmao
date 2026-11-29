import unittest

from drivers.SwitchWLAN.firmware.a3 import control_cpu_test as switch_control


class SaeCPU(switch_control.ControlCPU):
    switch_image = 'sae_cpu'
    switch_cases = 10
    switch_timeout = 5.0


if __name__ == '__main__':
    unittest.main()

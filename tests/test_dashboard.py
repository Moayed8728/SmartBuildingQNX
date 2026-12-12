
import unittest
from host.dashboard import rule_advice


class DashboardAdviceTests(unittest.TestCase):

    def setUp(self):
        self.packet = {
            "zones": [
                {"occ": 1, "PMV": 0.0, "CO2": 600}
            ],
            "price_JPY": 10,
            "P_bat_kW": 0,
            "P_pv_kW": 0,
            "SOC": 0.5,
            "trip": 0,
            "sensor_fault_mask": 0
        }

    def test_nominal(self):
        self.assertEqual(
            rule_advice(self.packet), "nominal"
        )

    def test_ventilation(self):
        self.packet["zones"][0]["CO2"] = 1200
        self.assertIn(
            "increase ventilation",
            rule_advice(self.packet)
        )

    def test_thermal_comfort(self):
        self.packet["zones"][0]["PMV"] = 0.8
        self.assertIn(
            "above PMV +0.5",
            rule_advice(self.packet)
        )

    def test_battery_trip(self):
        self.packet["trip"] = 1
        self.assertIn(
            "BATTERY TRIP ACTIVE",
            rule_advice(self.packet)
        )

    def test_sensor_fault(self):
        self.packet["sensor_fault_mask"] = 2
        self.assertIn(
            "sensor fault mask 0x2",
            rule_advice(self.packet)
        )

    def test_pv_surplus(self):
        self.packet["P_pv_kW"] = 70
        self.assertIn(
            "consider charging",
            rule_advice(self.packet)
        )


if __name__ == "__main__":
    unittest.main()

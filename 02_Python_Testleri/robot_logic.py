"""ROB-17: Sahte motor surucusuyle test edilebilen referans komut mantigi.
Bu model, ESP32 .ino firmware'ini CALISTIRMAZ; ayni kurallari Python'da sinar.
"""
from dataclasses import dataclass

VALID = {"F", "B", "L", "R", "S"}
WATCHDOG_MS = 500


@dataclass
class FakeMotor:
    direction: str = "S"
    pwm: int = 0
    def apply(self, direction: str, pwm: int) -> None:
        self.direction = direction
        self.pwm = pwm
    def stop(self) -> None:
        self.apply("S", 0)


class RobotController:
    def __init__(self, motor=None):
        self.motor = motor or FakeMotor()
        self.obstacle = True
        self.connected = False
        self.last_seen_ms = 0
        self.last_sequence = -1
        self.stop_reason = "BASLANGIC"

    def connect(self, now: int) -> None:
        self.connected = True
        self.last_seen_ms = now
        self.last_sequence = -1
        self.stop("BAGLANDI")

    def stop(self, reason: str) -> None:
        self.motor.stop()
        self.stop_reason = reason

    def disconnect(self) -> None:
        self.connected = False
        self.stop("BAGLANTI_KOPTU")

    def set_distance(self, cm: float | None) -> None:
        self.obstacle = cm is None or cm < 2 or cm > 400 or cm <= 20
        if self.obstacle and self.motor.direction == "F":
            self.stop("ENGEL_VEYA_OLCUM_YOK")

    def heartbeat(self, now: int, desired: str) -> bool:
        if not self.connected or desired not in VALID:
            return False
        if desired == "S":
            self.stop("KALP_ATISI_DUR")
            self.last_seen_ms = now
            return True
        if desired != self.motor.direction:
            return False
        self.last_seen_ms = now
        return True

    def command(self, seq: int, direction: str, now: int, pwm: int = 150) -> bool:
        if not self.connected or direction not in VALID or seq <= self.last_sequence:
            return False
        self.last_sequence = seq
        self.last_seen_ms = now
        if direction == "S":
            self.stop("KULLANICI_DUR")
        elif direction == "F" and self.obstacle:
            self.stop("ENGEL_VEYA_OLCUM_YOK")
        else:
            self.motor.apply(direction, max(0, min(255, pwm)))
        return True

    def tick(self, now: int) -> None:
        if self.motor.direction != "S" and now - self.last_seen_ms >= WATCHDOG_MS:
            self.stop("500MS_KOMUT_ZAMAN_ASIMI")

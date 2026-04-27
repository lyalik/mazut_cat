#!/usr/bin/env python3
"""
pi_nav_autonomy.py - High-Level Mission Controller for MAZUT-CAT v2.0
Зависимости: pip install pyserial
"""
import serial, time, threading, json

PORT = "/dev/ttyAMA0"
BAUD = 115200

class MazutCat:
    def __init__(self):
        self.ser = serial.Serial(PORT, BAUD, timeout=1)
        self.state = {"tilt":0.0, "level":0.0, "oil":0, "uv":0, "cap":0, "batt":100}
        self.mission = "IDLE"
        threading.Thread(target=self.read_loop, daemon=True).start()

    def read_loop(self):
        while True:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line.startswith("T:"):
                parts = line.replace("T:","").split(",")
                self.state["tilt"] = float(parts[0])
                self.state["level"] = float(parts[1])
                self.state["oil"] = int(parts[2])
                self.state["uv"] = int(parts[3])
                self.state["cap"] = int(parts[4])
            elif line == "EMERGENCY":
                print("⛔ АВАРИЯ. Остановка.")
                self.send("MOTOR_STOP")
                self.mission = "ABORT"

    def send(self, cmd): self.ser.write(f"{cmd}\n".encode())

    def mission_logic(self):
        print("🚀 Миссия запущена. Автономный цикл.")
        while self.mission != "ABORT":
            # Автозапуск скиммера при обнаружении мазута
            if self.state["oil"] == 1 and self.mission == "COLLECTING":
                self.send("SKIM_ON")
                self.send("PUMP_ON")
            elif self.state["oil"] == 0:
                self.send("SKIM_OFF")

            # Критический уровень бака
            if self.state["level"] >= 80.0:
                self.mission = "RETURN_UNLOAD"
                print("🛢️ Бак 80%. Возврат на выгрузку.")
                self.send("MOTOR_STOP")
                time.sleep(5) # Имитация возврата
                self.send("PUMP_OFF")
                self.send("SKIM_OFF")
                self.mission = "COLLECTING"
                print("✅ Выгрузка завершена. Возврат в зону.")

            # Крен или низкий заряд
            if abs(self.state["tilt"]) > 12.0 or self.state["batt"] < 20.0:
                self.send("MOTOR_STOP")
                self.send("SKIM_OFF")
                self.mission = "SAFE"
                print("⚠️ Безопасный режим. Ожидание.")
                time.sleep(30)
                self.mission = "COLLECTING"

            self.state["batt"] -= 0.01 # Имитация разряда
            time.sleep(1)

if __name__ == "__main__":
    cat = MazutCat()
    try:
        cat.mission_logic()
    except KeyboardInterrupt:
        print("\n🛑 Остановка оператором.")
        cat.send("MOTOR_STOP")
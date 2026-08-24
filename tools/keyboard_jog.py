#!/usr/bin/env python3
"""Keyboard jogging controller for the Teensy Stewart platform.

This program uses the firmware's direct PWM commands. Motion begins when a
mapped key is pressed and stops when it is released. Always keep the terminal
focused and use Space or Escape if motion must stop immediately.
"""

from __future__ import annotations

import argparse
import threading
import time

import serial
from pynput import keyboard


KEY_BINDINGS = {
    "q": (1, 1),
    "a": (1, -1),
    "w": (2, 1),
    "s": (2, -1),
    "e": (3, 1),
    "d": (3, -1),
    "r": (4, 1),
    "f": (4, -1),
    "t": (5, 1),
    "g": (5, -1),
    "y": (6, 1),
    "h": (6, -1),
}

MOVE_ALL_BINDINGS = {
    "1": 30,
    "2": 100,
}


class KeyboardJogController:
    def __init__(
        self,
        port: str,
        baud: int,
        pwm: int,
        show_serial: bool,
    ) -> None:
        self._serial = serial.Serial(port, baud, timeout=0.1)
        self._pwm = pwm
        self._show_serial = show_serial
        self._pressed: set[str] = set()
        self._move_all_pressed: set[str] = set()
        self._outputs = [0] * 6
        self._serial_lock = threading.Lock()
        self._running = threading.Event()
        self._running.set()
        self._reader = threading.Thread(
            target=self._read_serial,
            name="teensy-serial-reader",
            daemon=True,
        )

    def run(self) -> None:
        # Opening a Teensy serial port can reset the board. Give it time to
        # restart, then establish a known stopped state before accepting keys.
        time.sleep(2.0)
        self._send("STOP")
        self._reader.start()
        self._print_controls()

        listener = keyboard.Listener(
            on_press=self._on_press,
            on_release=self._on_release,
        )

        try:
            listener.start()
            listener.join()
        except KeyboardInterrupt:
            listener.stop()
        finally:
            self._running.clear()
            self._emergency_stop()
            self._serial.close()

    def _on_press(self, key: keyboard.Key | keyboard.KeyCode) -> bool | None:
        if key == keyboard.Key.esc:
            self._emergency_stop()
            return False

        if key == keyboard.Key.space:
            self._emergency_stop()
            return None

        character = self._character(key)
        if character in MOVE_ALL_BINDINGS:
            if character in self._move_all_pressed:
                return None

            self._move_all_pressed.add(character)
            self._pressed.clear()
            self._outputs = [0] * 6
            position = MOVE_ALL_BINDINGS[character]
            positions = " ".join([str(position)] * 6)
            self._send(f"MOVEALL {positions}")
            print(f"All actuators: MOVE {position} mm")
            return None

        if character not in KEY_BINDINGS or character in self._pressed:
            return None

        self._pressed.add(character)
        actuator, _ = KEY_BINDINGS[character]
        self._update_actuator(actuator)
        return None

    def _on_release(self, key: keyboard.Key | keyboard.KeyCode) -> None:
        character = self._character(key)

        if character in self._move_all_pressed:
            self._move_all_pressed.remove(character)
            return

        if character not in KEY_BINDINGS or character not in self._pressed:
            return

        self._pressed.remove(character)
        actuator, _ = KEY_BINDINGS[character]
        self._update_actuator(actuator)

    @staticmethod
    def _character(key: keyboard.Key | keyboard.KeyCode) -> str | None:
        character = getattr(key, "char", None)
        return character.lower() if character else None

    def _update_actuator(self, actuator: int) -> None:
        direction = 0
        for character in self._pressed:
            mapped_actuator, mapped_direction = KEY_BINDINGS[character]
            if mapped_actuator == actuator:
                direction += mapped_direction

        # Pressing extend and retract together safely produces zero output.
        direction = max(-1, min(1, direction))
        output = direction * self._pwm
        index = actuator - 1

        if output == self._outputs[index]:
            return

        self._outputs[index] = output
        self._send(f"PWM {actuator} {output}")
        print(f"Actuator {actuator}: PWM {output}")

    def _emergency_stop(self) -> None:
        self._pressed.clear()
        self._move_all_pressed.clear()
        self._outputs = [0] * 6
        if self._serial.is_open:
            self._send("STOP")
        print("All actuators stopped")

    def _send(self, command: str) -> None:
        with self._serial_lock:
            self._serial.write(f"{command}\n".encode("ascii"))
            self._serial.flush()

    def _read_serial(self) -> None:
        while self._running.is_set() and self._serial.is_open:
            try:
                line = self._serial.readline().decode(
                    "utf-8", errors="replace"
                ).strip()
            except serial.SerialException:
                self._running.clear()
                return

            if line and self._show_serial:
                print(f"Teensy: {line}")

    def _print_controls(self) -> None:
        print(f"Connected to {self._serial.port} at PWM {self._pwm}")
        print("Hold a key to move; release it to stop that actuator.")
        print("Actuator 1: Q extend, A retract")
        print("Actuator 2: W extend, S retract")
        print("Actuator 3: E extend, D retract")
        print("Actuator 4: R extend, F retract")
        print("Actuator 5: T extend, G retract")
        print("Actuator 6: Y extend, H retract")
        print("1: move all actuators to 30 mm")
        print("2: move all actuators to 100 mm")
        print("Space: stop all")
        print("Escape: stop all and exit")


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Jog Teensy Stewart-platform actuators with the keyboard."
    )
    parser.add_argument(
        "--port",
        default="/dev/teensy-motion",
        help=(
            "Teensy serial port "
            "(default: /dev/teensy-motion)"
        ),
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--pwm",
        type=int,
        default=60,
        help="Direct PWM magnitude (1-255, default: 60)",
    )
    parser.add_argument(
        "--show-serial",
        action="store_true",
        help="Print Teensy responses and ADC telemetry",
    )
    arguments = parser.parse_args()

    if not 1 <= arguments.pwm <= 255:
        parser.error("--pwm must be between 1 and 255")

    return arguments


def main() -> None:
    arguments = parse_arguments()
    controller = KeyboardJogController(
        port=arguments.port,
        baud=arguments.baud,
        pwm=arguments.pwm,
        show_serial=arguments.show_serial,
    )
    controller.run()


if __name__ == "__main__":
    main()

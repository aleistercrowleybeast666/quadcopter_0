"""Cross-check a compiled R1 devicetree and ELF against the PCB, without hardware."""
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

sys.path.insert(0, str(Path(os.environ["ZEPHYR_BASE"]) / "scripts/dts/python-devicetree/src"))
from devicetree import dtlib


def require(ok, detail):
    if not ok:
        raise SystemExit(f"Board check failed: {detail}")


def check(build):
    board = Path(__file__).resolve().parents[2] / "Hardware/NanoV1_R1/mcu.json"
    u1 = json.loads(board.read_text(encoding="utf-8"))["parts"][0]
    require(u1["ref"] == "U1" and u1["value"] == "STM32G474CEU6", "U1 package")
    nodes = dtlib.DT(str(build / "zephyr.dts"))
    labels = nodes.label2node
    used = set()

    def pin(net, port, line):
        expected = u1["names"][u1["pins"].index(net)].split("-")[0]
        actual = f"P{port}{line}"
        require(actual == expected, f"{net} expected {expected}, got {actual}")
        require(actual not in used, f"shared pin {actual}")
        used.add(actual)

    def gpio(node, prop, nets, flags):
        cells = list(struct.iter_unpack(">III", node.props[prop].value))
        require(len(cells) == len(nets), prop)
        for (handle, line, value), net in zip(cells, nets):
            require(value == flags, f"{net} GPIO flags")
            port = next(p for p in "ABC" if labels[f"gpio{p.lower()}"] == nodes.phandle2node[handle])
            pin(net, port, line)

    def peripheral(bus, nets, af):
        node = labels[bus]
        require(node.props["status"].to_string() == "okay", bus)
        mux = node.props["pinctrl-0"].to_nodes()
        require(len(mux) == len(nets), bus)
        for signal, net in zip(mux, nets):
            config = signal.props["pinmux"].to_num()
            require(config & 31 == af, f"{net} AF")
            pin(net, chr(ord("A") + (config >> 9)), (config >> 5) & 15)

    peripheral("spi1", ["SPI1_SCK", "SPI1_MISO", "SPI1_MOSI"], 5)
    peripheral("spi2", ["SPI2_SCK", "SPI2_MISO", "SPI2_MOSI"], 5)
    peripheral("usart3", ["DBG_TX", "DBG_RX"], 7)
    peripheral("usart1", ["AUX_RX"], 7)
    gpio(labels["spi1"], "cs-gpios", ["IMU_CS"], 0x11)
    gpio(labels["spi2"], "cs-gpios", ["BARO_CS", "FLASH_CS", "RF_CS"], 0x11)
    gpio(labels["imu"], "int-gpios", ["IMU_DRDY"], 0)
    gpio(labels["barometer"], "int-gpios", ["BARO_INT"], 0)
    gpio(nodes.get_node("/zephyr,user"), "inhibit-gpios",
         ["PWM1", "PWM2", "PWM3", "PWM4", "FPV_EN"], 0)
    for sensor, bus in (("imu", "spi1"), ("barometer", "spi2")):
        require(labels[sensor].parent == labels[bus] and
                labels[sensor].props["reg"].to_num() == 0, sensor)
    for port in ("usart1", "usart3"):
        require(labels[port].props["current-speed"].to_num() == 115200, port)
    require(nodes.get_node("/chosen").props["zephyr,console"].to_path() == labels["usart3"],
            "console")
    require(labels["clk_hse"].props["clock-frequency"].to_num() == 8_000_000, "HSE")
    require(labels["rcc"].props["clock-frequency"].to_num() == 170_000_000, "SYSCLK")
    require(labels["timers4"].props["status"].to_string() == "disabled", "TIM4")
    config = set((build / ".config").read_text(encoding="utf-8").splitlines())
    require("CONFIG_HEAP_MEM_POOL_SIZE=0" in config and
            not {"CONFIG_PWM=y", "CONFIG_USB_DEVICE_DRIVER=y", "CONFIG_SENSOR=y"} & config,
            "inhibits / heap")
    nm = subprocess.check_output(["arm-zephyr-eabi-nm", "--defined-only",
                                  str(build / "zephyr.elf")], text=True)
    symbols = {row.split()[-1] for row in nm.splitlines() if row.strip()}
    required = {"soc_early_init_hook", "Icm_DecodeBurst", "Bmp390_Read",
                "Attitude_Update", "Flow_PushByte"}
    require(required <= symbols, required - symbols)
    require(not any(name.startswith(("MotorPwm_", "Safety_", "FlightControl_"))
                    for name in symbols), "unexpected actuator or flight path")
    print(f"PASS R1: {len(used)} pins, clocks, console, inhibited TIM4, static heap, sensor ELF")


if __name__ == "__main__":
    check(Path(sys.argv[1]) / "zephyr")

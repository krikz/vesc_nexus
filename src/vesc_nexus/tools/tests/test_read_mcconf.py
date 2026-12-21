"""Тесты read_mcconf: разбор mc_configuration по confgenerator.c, сборка обратно байт в байт, версия прошивки.

Железо, сокет и сама прошивка не нужны: функция сериализации — короткий отрывок в стиле confgenerator.c (все виды
полей, что встречаются в mcconf прошивки 6.05), конфиг собирается из сырых чисел.
"""
import json
import math
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import read_mcconf as tool  # noqa: E402

SNIPPET = """
#include "confgenerator.h"

int32_t confgenerator_serialize_mcconf(uint8_t *buffer, const mc_configuration *conf) {
	int32_t ind = 0;

	buffer_append_uint32(buffer, MCCONF_SIGNATURE, &ind);

	buffer[ind++] = conf->pwm_mode;
	buffer[ind++] = conf->motor_type;
	buffer_append_float32_auto(buffer, conf->l_current_max, &ind);
	buffer_append_float16(buffer, conf->l_min_duty, 10000, &ind);
	buffer[ind++] = (uint8_t)conf->l_temp_fet_start;
	buffer[ind++] = (int8_t)conf->hall_table[0];
	buffer_append_float32(buffer, conf->foc_motor_l, 1e8, &ind);
	buffer_append_int16(buffer, conf->m_ntc_motor_beta, &ind);
	buffer_append_uint16(buffer, conf->foc_hfi_samples, &ind);
	buffer[ind++] = conf->foc_sensor_mode;
	buffer_append_float32_auto(buffer, conf->foc_hall_interp_erpm, &ind);
	return ind;
}

int32_t confgenerator_serialize_appconf(uint8_t *buffer, const app_configuration *conf) {
	int32_t ind = 0;
	buffer_append_uint32(buffer, APPCONF_SIGNATURE, &ind);
	return ind;
}
"""

HEADER = "#define MCCONF_SIGNATURE\t\t1065524471\n#define APPCONF_SIGNATURE\t\t486554156\n"

# Ответ COMM_FW_VERSION левого переднего VESC Rob Box, 21.12.2026: прошивка 6.05, плата «60».
FW_REPLY_LEFT_FRONT = bytes.fromhex("0006053630003d005a00085134303739323600000000000000000000000000")


def config_bytes(signature=1065524471, current_max=33.35, min_duty_raw=50, temp=80, hall=-1, motor_l_raw=46632,
                 beta=3380, samples=1, sensor_mode=2, interp=150.0) -> bytes:
    return (struct.pack(">IBB", signature, 1, 2)
            + struct.pack(">I", tool.float32_auto_encode(current_max))
            + struct.pack(">h", min_duty_raw)
            + struct.pack(">Bb", temp, hall)
            + struct.pack(">i", motor_l_raw)
            + struct.pack(">hH", beta, samples)
            + struct.pack(">B", sensor_mode)
            + struct.pack(">I", tool.float32_auto_encode(interp)))


@pytest.fixture
def specs():
    return tool.parse_serializer(SNIPPET)


def test_serializer_fields_in_order_with_kinds_and_scales(specs):
    assert [(spec.name, spec.kind, spec.scale) for spec in specs] == [
        ("MCCONF_SIGNATURE", "uint32", 1.0),
        ("pwm_mode", "uint8", 1.0),
        ("motor_type", "uint8", 1.0),
        ("l_current_max", "float32_auto", 1.0),
        ("l_min_duty", "float16", 10000.0),
        ("l_temp_fet_start", "uint8", 1.0),
        ("hall_table[0]", "int8", 1.0),
        ("foc_motor_l", "float32", 1e8),
        ("m_ntc_motor_beta", "int16", 1.0),
        ("foc_hfi_samples", "uint16", 1.0),
        ("foc_sensor_mode", "uint8", 1.0),
        ("foc_hall_interp_erpm", "float32_auto", 1.0),
    ]


def test_unknown_write_to_the_buffer_is_an_error_not_a_skip():
    broken = SNIPPET.replace("buffer_append_int16(buffer, conf->m_ntc_motor_beta, &ind);",
                             "buffer_append_float16_magic(buffer, conf->x, &ind);")
    with pytest.raises(ValueError, match="не понимаю"):
        tool.parse_serializer(broken)


def test_decode_reads_every_kind(specs):
    values = tool.decode(config_bytes(), specs)
    assert values["MCCONF_SIGNATURE"].raw == 1065524471
    assert values["l_current_max"].value == pytest.approx(33.35, rel=1e-6)
    assert values["l_min_duty"].value == pytest.approx(0.005)
    assert values["hall_table[0]"].value == -1
    assert values["foc_motor_l"].value == pytest.approx(0.00046632)
    assert values["m_ntc_motor_beta"].value == 3380
    assert values["foc_sensor_mode"].raw == 2
    assert values["foc_hall_interp_erpm"].value == pytest.approx(150.0)


def test_encode_rebuilds_the_config_byte_for_byte(specs):
    for config in (config_bytes(), config_bytes(current_max=-60.0, min_duty_raw=-7, hall=127, interp=0.0)):
        assert tool.encode(tool.decode(config, specs), specs) == config


def test_changing_one_field_changes_only_its_bytes(specs):
    config = config_bytes()
    values = tool.decode(config, specs)
    spec = next(spec for spec in specs if spec.name == "foc_hall_interp_erpm")
    values[spec.name] = tool.with_value(spec, 50.0)
    rebuilt = tool.encode(values, specs)
    assert rebuilt[:-4] == config[:-4]
    assert tool.decode(rebuilt, specs)["foc_hall_interp_erpm"].value == pytest.approx(50.0)


def test_scaled_fields_truncate_like_the_c_cast(specs):
    spec = next(spec for spec in specs if spec.name == "l_min_duty")
    assert tool.with_value(spec, 0.00579).raw == 57  # (int16_t)(57.9) — обрезка, не округление
    assert tool.with_value(spec, -0.00579).raw == -57


@pytest.mark.parametrize("number", [0.0, 1.0, -1.0, 0.005, 33.35, -33.35, 150.0, 1.38e6, 2.6952e-2, 1e-30])
def test_float32_auto_round_trip(number):
    raw = tool.float32_auto_encode(number)
    assert tool.float32_auto_decode(raw) == pytest.approx(number, rel=2e-7, abs=1e-37)
    assert tool.float32_auto_encode(tool.float32_auto_decode(raw)) == raw


def test_wrong_length_means_wrong_firmware(specs):
    with pytest.raises(ValueError, match="версия прошивки"):
        tool.decode(config_bytes() + b"\x00", specs)


def test_fw_version_of_the_robot_vesc():
    fw = tool.parse_fw_version(FW_REPLY_LEFT_FRONT)
    assert (fw["major"], fw["minor"], fw["hw"]) == (6, 5, "60")
    assert fw["uuid"] == "3d005a000851343037393236"
    assert fw["confgenerator"].endswith("/release_6_05/confgenerator.c")


def test_only_read_commands_are_sent():
    can_id, data = tool.request_frame(49, tool.COMM_GET_MCCONF)
    assert can_id >> 8 == tool.can_tool.CAN_PACKET_PROCESS_SHORT_BUFFER and can_id & 0xFF == 49
    assert data == bytes([tool.can_tool.DEFAULT_SENDER_ID, 0, 14])
    with pytest.raises(ValueError):
        tool.request_frame(49, 13)  # COMM_SET_MCCONF — не из чтения
    with pytest.raises(ValueError):
        tool.request_frame(tool.can_tool.DEFAULT_SENDER_ID, tool.COMM_FW_VERSION)


def test_decode_command_checks_signature_and_prints_chosen_fields(tmp_path, capsys):
    (tmp_path / "confgenerator.c").write_text(SNIPPET, encoding="utf-8")
    (tmp_path / "confgenerator.h").write_text(HEADER, encoding="utf-8")
    dump = tmp_path / "mcconf.jsonl"
    dump.write_text(
        json.dumps({"id": 49, "fw": tool.parse_fw_version(FW_REPLY_LEFT_FRONT), "mcconf_hex": config_bytes().hex()}) + "\n"
        + json.dumps({"id": 94, "mcconf_error": "нет ответа"}) + "\n",
        encoding="utf-8",
    )
    status = tool.main(["decode", str(dump), "--confgenerator", str(tmp_path / "confgenerator.c"),
                        "--header", str(tmp_path / "confgenerator.h"), "--fields", "foc_*"])
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert status == 1  # VESC 94 без конфига
    assert lines[0]["fields"] == {"foc_motor_l": pytest.approx(0.00046632), "foc_hfi_samples": 1,
                                  "foc_sensor_mode": "2 (hall)", "foc_hall_interp_erpm": 150.0}
    assert lines[1] == {"id": 94, "error": "нет ответа"}

    dump.write_text(json.dumps({"id": 49, "mcconf_hex": config_bytes(signature=123).hex()}) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="подпись"):
        tool.main(["decode", str(dump), "--confgenerator", str(tmp_path / "confgenerator.c"),
                   "--header", str(tmp_path / "confgenerator.h")])

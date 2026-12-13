import hashlib
import http.client
import importlib.util
import io
import json
import struct
import threading
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import quote

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("seyond_sim", ROOT / "simulator/seyond_sim.py")
sim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim)
packets = sim.sp


def state(model="FalconK", layout="sphere", faults=()):
    return sim.State(
        SimpleNamespace(
            model=model,
            layout=layout,
            fault=list(faults),
            require_start=False,
            serial="SIM0123456789",
            host_ip="127.0.0.1",
            sensor_ip="127.0.0.1",
            log_commands=False,
            rate=10.0,
        )
    )


def test_crc_has_independent_known_answers():
    # Standard CRC-32C check vector, with the protocol's four excluded bytes inserted.
    data = b"123456\x00\x00\x00\x00789"
    assert packets.checksum(data, len(data)) == 0xE3069283
    wire = bytes.fromhex(
        "6a17040016083701291f46000000e00171bdabeadd0e17420302c3a80300"
        "000000007e01fee90d0000002a0000000000e60100000000000000000000"
        "00000000000000000000"
    )
    assert len(wire) == 70
    assert packets.checksum(wire, len(wire)) == 0x1F290137


def test_point_bit_packing_matches_native_wire_goldens():
    assert packets.channel_point(65537, 0xD5, point_type=1, elongation=10) == bytes.fromhex(
        "0100aba5"
    )
    assert packets.co_channel_point(1, 0xABC, second_return=1, firing=1) == bytes.fromhex(
        "bc1a00c0"
    )
    assert packets.pack_bits([(-1, 9, True), (2, 7, False)], 16) == bytes.fromhex("ff05")
    with pytest.raises(ValueError, match="fit"):
        packets.pack_bits([(512, 9, False)], 16)
    with pytest.raises(ValueError, match="packed"):
        packets.pack_bits([(0, 1, False)], 16)


@pytest.mark.parametrize(
    "model,layout",
    [
        ("FalconK", "sphere"),
        ("RobinW", "sphere"),
        ("RobinW", "compact"),
        ("RobinE1X", "sphere"),
        ("RobinE1X", "compact"),
        ("HummingbirdD1", "compact"),
    ],
)
@pytest.mark.parametrize("mode", [1, 2, 3])
def test_frames_have_complete_lengths_crc_and_return_layout(model, layout, mode):
    sensor = state(model, layout)
    sensor.set("return_mode", str(mode))
    frame = sim.build_frame(sensor, 17, blocks_per_packet=2, packets_per_frame=3)
    assert len(frame) == 3
    header_size = packets.SIZEOF_FALCON_PACKET if model == "FalconK" else packets.SIZEOF_DATA_PACKET
    for index, packet in enumerate(frame):
        assert struct.unpack_from("<I", packet, 10)[0] == len(packet)
        assert struct.unpack_from("<I", packet, 6)[0] == packets.checksum(packet, len(packet))
        assert struct.unpack_from("<QH", packet, 26) == (17, index)
        item_word = struct.unpack_from("<I", packet, 38)[0]
        item_size = struct.unpack_from("<H", packet, 42)[0]
        assert item_word >> 8 == 2
        assert len(packet) == header_size + 2 * item_size
        flags = struct.unpack_from("<H", packet, 48)[0]
        assert (flags >> 2) & 7 == mode
        assert bool(flags & (1 << 11)) == (index == 0)
        assert bool(flags & (1 << 7)) == (index == 2)


@pytest.mark.parametrize("rate", [5, 10, 20])
def test_temporary_stall_resumes_at_each_supported_rate(monkeypatch, rate):
    now, sent = [0.0], []

    class Stop:
        calls = 0

        def is_set(self):
            self.calls += 1
            return self.calls > 40

        def wait(self, delay):
            now[0] += delay

    class Socket:
        def setsockopt(self, *args):
            pass

        def sendto(self, *args):
            sent.append(now[0])

    sensor = state()
    sensor.args.udp_port = 8010
    sensor.args.stall_after, sensor.args.stall_s = 1, 0.2
    sensor.args.blocks = sensor.args.packets = 1
    sensor.i_config["motor galvo_framerate"] = str(rate)
    monkeypatch.setattr(sim.socket, "socket", lambda *args: Socket())
    monkeypatch.setattr(sim.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(sim, "build_frame", lambda *args: [b"packet"])
    sim.emitter(sensor, Stop())
    assert len(sent) > 1
    assert sent[1] - sent[0] == pytest.approx(0.2 + 1 / rate)


@pytest.mark.parametrize("model", sorted(sim.MODELS))
def test_calibration_envelopes_are_model_specific_and_checksummed(model):
    sensor = state(model)
    table = sensor.anglehv_table()
    if model == "FalconK":
        assert table == b""
        return
    assert len(table) > packets.SIZEOF_DATA_PACKET
    assert struct.unpack_from("<I", table, 10)[0] == len(table)
    assert struct.unpack_from("<I", table, 6)[0] == packets.checksum(table, len(table))
    assert sensor.anglehv_table() is table


@pytest.mark.parametrize("keepalive", [False, True])
def test_http_control_protocol_uses_real_loopback_requests(keepalive):
    sensor = state(faults=["http-keepalive"] if keepalive else [])
    handler = type("Handler", (sim.ControlHttp,), {"state": sensor})
    server = sim.HTTPServer(("127.0.0.1", 0), handler)
    thread = threading.Thread(target=server.serve_forever)
    thread.start()
    connection = http.client.HTTPConnection(*server.server_address, timeout=2)
    try:
        for query, expected in [
            # Real firmware answers with one letter; the SDK reads "model: %c".
            ("get_model", b"k"),
            ("model", b"k"),
            ("set_roi=1.5%2C-2.5", b"OK"),
            ("get_roi", b"1.5,-2.5"),
            ("get_missing", b"error: no such attribute"),
            ("get_mode_status", b"3,3,2,379"),
            ("get_udp_ports_ip", b"8010,8010,8010,127.0.0.1"),
        ]:
            connection.request("GET", "/command/?" + query)
            response = connection.getresponse()
            assert response.status == 200
            assert response.read() == expected
            assert response.will_close is not keepalive
        connection.request("GET", "/invalid")
        response = connection.getresponse()
        assert response.status == 404
        response.read()
    finally:
        connection.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
        assert not thread.is_alive()


@pytest.mark.parametrize("model", ["FalconK", "HummingbirdD1"])
def test_http_start_and_stop_control_the_stream(model):
    """seyond_config.py drives streaming over HTTP on 8010, not only over TCP.

    raw_command() treats an empty HTTP body as a failure and falls back to the
    control port, which stays deliberately silent for start and stop, so the
    HTTP side has to acknowledge them explicitly.
    """
    sensor = state(model=model)
    handler = type("Handler", (sim.ControlHttp,), {"state": sensor})
    server = sim.HTTPServer(("127.0.0.1", 0), handler)
    thread = threading.Thread(target=server.serve_forever)
    thread.start()
    connection = http.client.HTTPConnection(*server.server_address, timeout=2)
    try:
        for command, streaming in [
            ("stop", False),
            ("start", True),
            ("stop", False),
            ("start direct 2371", True),
        ]:
            connection.request("GET", "/command/?" + quote(command, safe=""))
            response = connection.getresponse()
            assert response.status == 200
            assert response.read() == b"OK"
            assert sensor.streaming is streaming
    finally:
        connection.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
        assert not thread.is_alive()


def test_tcp_configuration_and_streaming_dispatch():
    sensor = state()
    handler = object.__new__(sim.ControlTcpHandler)
    assert handler.dispatch("stop", sensor) is None
    assert not sensor.streaming
    assert "stream_status=0" in handler.dispatch("get_status", sensor)
    assert handler.dispatch("start 8010", sensor) is None
    assert sensor.streaming
    for command, expected in [
        # lidar_communication.cpp parses the model reply as "model: %c".
        ("get_model", "model: k"),
        ("get_sn", sensor.args.serial),
        ("set_network 127.0.0.1", "OK"),
    ]:
        assert handler.dispatch(command, sensor) == expected
    # save_config and save_network are in no SDK source and in no manual, so
    # they are unknown here too: a driver that sends either sees the error it
    # would see on the device, instead of a simulator agreeing it worked.
    assert handler.dispatch("save_config", sensor).startswith("error:")
    assert sensor.get("save_network") is None
    assert handler.dispatch("set_i_config motor galvo_framerate 20", sensor) == "OK"
    assert sensor.frame_rate == 20
    assert handler.dispatch("get_frame_rate", sensor) == "20"
    assert json.loads(handler.dispatch("get_i_config motor galvo_framerate", sensor)) == {
        "response": {"galvo_framerate": "20"}
    }
    assert (
        json.loads(handler.dispatch("get_network", sensor))["response"]["IPv4"]["IP"] == "127.0.0.1"
    )
    assert handler.dispatch("unsupported", sensor).startswith("error:")
    sensor.faults.add("tcp-error-reply")
    assert handler.dispatch("start", sensor).startswith("error:")


@pytest.mark.parametrize(
    "model,letter",
    [
        ("FalconK", "k"),
        ("RobinW", "w"),
        # The SDK names no letter for these two, so neither gets one here.
        ("RobinE1X", "?"),
        ("HummingbirdD1", "?"),
    ],
)
def test_every_model_keeps_its_rate_where_the_sdk_reads_it(model, letter):
    """One config key holds every model's rate, and no other key is a rate.

    A write to any other section is accepted and then has no effect, which is
    how the device behaves and the only way a driver that writes the wrong key
    is caught here rather than on hardware.
    """
    sensor = state(model)
    handler = object.__new__(sim.ControlTcpHandler)
    assert handler.dispatch("get_model", sensor) == f"model: {letter}"
    assert handler.dispatch("set_i_config motor galvo_framerate 15", sensor) == "OK"
    assert sensor.frame_rate == 15
    assert handler.dispatch("get_frame_rate", sensor) == "15"
    assert handler.dispatch("set_i_config spad frame_rate 20", sensor) == "OK"
    assert sensor.frame_rate == 15


@pytest.mark.parametrize("fault", [None, "cal-md5-mismatch", "cal-no-trailer"])
@pytest.mark.parametrize("command", ["download_cal_file 0", "download_cal_file 1", "get_sn_yaml"])
def test_tcp_calibration_envelope_and_faults(command, fault):
    sensor = state(faults=[fault] if fault else [])
    handler = object.__new__(sim.ControlTcpHandler)
    handler.wfile = io.BytesIO()
    handler.send_cal_file(command, sensor)
    data = handler.wfile.getvalue()
    size = struct.unpack_from(">I", data)[0]
    body, trailer = data[4 : 4 + size], data[4 + size :]
    assert body == sim.cal_file_body(command, sensor).encode()
    assert sensor.args.serial.encode() in body
    expected = hashlib.md5(body, usedforsecurity=False).hexdigest().encode()
    assert trailer == (b"" if fault == "cal-no-trailer" else b"0" * 32 if fault else expected)
    if fault == "cal-md5-mismatch":
        assert trailer != expected


@pytest.mark.parametrize(
    "fault",
    [
        "unsupported-type",
        "giant-item-number",
        "mismatched-return-mode",
        "never-first-subframe",
        "no-last-subframe",
        "bad-checksum",
        "oversize-size-field",
        "undersize-size-field",
        "truncated",
        "runt",
    ],
)
def test_packet_faults_change_the_intended_wire_field(fault):
    good = sim.build_frame(state(), 1, 1, 1)[0]
    bad = sim.build_frame(state(faults=[fault]), 1, 1, 1)[0]
    if fault == "runt":
        assert len(bad) == 8
    elif fault == "truncated":
        assert len(bad) == len(good) // 2
    elif fault in ("oversize-size-field", "undersize-size-field"):
        assert struct.unpack_from("<I", bad, 10)[0] == (
            len(bad) + 4096 if fault.startswith("over") else 4
        )
    elif fault == "bad-checksum":
        assert struct.unpack_from("<I", bad, 6)[0] != packets.checksum(bad, len(bad))
    else:
        assert struct.unpack_from("<I", bad, 6)[0] == packets.checksum(bad, len(bad))
        word = struct.unpack_from("<I", bad, 38)[0]
        flags = struct.unpack_from("<H", bad, 48)[0]
        if fault == "unsupported-type":
            assert word & 255 == 99
        elif fault == "giant-item-number":
            assert word >> 8 == 0xFFFFFF
        elif fault == "mismatched-return-mode":
            assert (flags >> 2) & 7 == 2
        else:
            assert not flags & (1 << (11 if fault == "never-first-subframe" else 7))

"""Exercise the actual Humble wire types used by the MCU and the Bridge."""

from rclpy.serialization import deserialize_message, serialize_message

from microros_stm32h723_bridge.srv import ReadMotorParameters


def test_scan_cannot_send_register_addresses_or_values():
    request = ReadMotorParameters.Request
    assert request.get_fields_and_field_types() == {
        'snapshot_id': 'uint64', 'boot_id': 'uint64', 'control_epoch': 'uint32',
        'command_sequence': 'uint32', 'page': 'uint8',
    }
    for page in range(8):
        query = request(snapshot_id=2**64-1, boot_id=2**63+1, control_epoch=42,
                        command_sequence=2**32-1, page=page)
        assert deserialize_message(serialize_message(query), request) == query


def test_page_keeps_uint32_bits_and_read_status_distinct_from_zero():
    response = ReadMotorParameters.Response
    msg = response(state=response.READY, snapshot_id=2**63+1, boot_id=2**64-1,
                   control_epoch=9, command_sequence=7, page=7, duration_ms=702)
    assert len(msg.register_ids) == len(msg.results) == len(msg.raw_values) == 24
    msg.register_ids = [4, 5, 6, 7, 8, 9, 11, 12, 13, 14, 20, 21, 22, 23, 24,
                        25, 26, 27, 28, 31, 32, 33, 34, 36]
    msg.results = [response.TIMEOUT, response.OK, response.TX_ERROR,
                   response.OK, response.OK, response.OK, response.NONFINITE] + [response.OK]*17
    msg.raw_values = [0, 0xc0000000, 0, 4, 5, 0xffffffff, 0x7fc00000] + [0]*17
    payload = serialize_message(msg)
    assert len(payload) < 256
    result = deserialize_message(payload, response)
    assert result == msg
    assert result.raw_values[0] == result.raw_values[18] == 0
    assert result.results[0] != result.results[18]

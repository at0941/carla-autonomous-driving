"""Client binding is explicit and does not tick or import CARLA."""

# ruff: noqa: TID251 -- adapter binding test, never a core dependency

from unittest.mock import Mock

import pytest

from carla_adapter.control_cycle import AcknowledgedPacketActuator


def test_binding_forwards_client_and_both_clocks():
    adapter, client, packet, clock = Mock(), Mock(), Mock(), Mock()
    bound = AcknowledgedPacketActuator(adapter, client)
    bound.apply_packet(packet, episode_id="e", sim_time_s=2, clock=clock)
    adapter.apply_packet.assert_called_once_with(
        packet, episode_id="e", sim_time_s=2, clock=clock, client=client,
    )
    client.tick.assert_not_called()
    bound.stop()
    adapter.stop.assert_called_once_with()


def test_binding_requires_acknowledged_client():
    with pytest.raises(ValueError):
        AcknowledgedPacketActuator(Mock(), None)

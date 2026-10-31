"""Acknowledged actuator binding for the shared control cycle; never ticks."""


class AcknowledgedPacketActuator:
    """Bind FixedVehicleAdapter.apply_packet to its acknowledged client path."""

    def __init__(self, adapter, client):
        if client is None:
            raise ValueError("Acknowledged dispatch requires a client")
        self.adapter = adapter
        self.client = client

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        return self.adapter.apply_packet(
            packet, episode_id=episode_id, sim_time_s=sim_time_s,
            clock=clock, client=self.client,
        )

    def stop(self):
        # The existing adapter's emergency stop is best effort/asynchronous.
        # A successful return here is not evidence of measured vehicle stopping.
        return self.adapter.stop()

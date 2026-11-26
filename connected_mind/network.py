from __future__ import annotations

import math
import random
from typing import Any

from connected_mind.models import Robot


class MeshNetworkSimulator:
    """Realistic industrial wireless mesh simulator supporting packet loss, latency jitter, and split-brain partitions."""

    def __init__(self, seed: int = 42, partition_x: float = 600.0) -> None:
        self._rng = random.Random(seed)
        self.packet_loss_rate: float = 0.0        # 0.0 to 0.6
        self.latency_ms: float = 12.0             # nominal mesh RTT
        self.partition_active: bool = False       # split-brain: West (x < partition_x) vs East (x >= partition_x)
        self.partition_x: float = partition_x

        self.packets_sent: int = 0
        self.packets_dropped: int = 0
        self.partition_blocks: int = 0
        self.island_merges: int = 0

    def reset_stats(self) -> None:
        self.packets_sent = 0
        self.packets_dropped = 0
        self.partition_blocks = 0
        self.island_merges = 0

    def set_packet_loss(self, rate: float) -> None:
        self.packet_loss_rate = max(0.0, min(0.65, float(rate)))

    def set_partition(self, active: bool) -> bool:
        """Toggle split-brain network partition. Returns True when transitioning from partitioned -> unified (merge)."""
        was_active = self.partition_active
        self.partition_active = active
        if was_active and not active:
            self.island_merges += 1
            return True
        return False

    def island_of(self, x: float) -> int:
        if not self.partition_active:
            return 0
        return 0 if x < self.partition_x else 1

    def can_communicate(self, a: Robot, b: Robot) -> bool:
        """Return True if a P2P radio packet from robot `a` reaches robot `b` under current RF/partition conditions."""
        self.packets_sent += 1

        # 1. Split-brain RF partition blocks all cross-island traffic
        if self.partition_active and self.island_of(a.x) != self.island_of(b.x):
            self.partition_blocks += 1
            self.packets_dropped += 1
            return False

        # 2. Range attenuation + configured packet loss
        dist = math.hypot(a.x - b.x, a.y - b.y)
        if dist > max(a.mesh_radio_radius, b.mesh_radio_radius) * 1.15:
            self.packets_dropped += 1
            return False

        effective_loss = self.packet_loss_rate + max(0.0, (dist / max(1.0, a.mesh_radio_radius) - 0.75) * 0.25)
        if effective_loss > 0.0 and self._rng.random() < effective_loss:
            self.packets_dropped += 1
            return False

        return True

    def stats(self) -> dict[str, Any]:
        delivery_pct = (
            100.0 * (self.packets_sent - self.packets_dropped) / self.packets_sent
            if self.packets_sent > 0
            else 100.0
        )
        return {
            "packet_loss_rate": round(self.packet_loss_rate, 2),
            "latency_ms": round(self.latency_ms + self.packet_loss_rate * 95.0, 1),
            "partition_active": self.partition_active,
            "partition_x": self.partition_x,
            "packets_sent": self.packets_sent,
            "packets_dropped": self.packets_dropped,
            "partition_blocks": self.partition_blocks,
            "island_merges": self.island_merges,
            "delivery_pct": round(delivery_pct, 1),
        }

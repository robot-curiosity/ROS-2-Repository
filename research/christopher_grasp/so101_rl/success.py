from dataclasses import dataclass


@dataclass
class PickupTracker:
    held_seconds: float = 0.0

    def update(self, height, initial_height, supported, grasp_contact, dt):
        valid = height - initial_height >= 0.03 and not supported and grasp_contact
        self.held_seconds = self.held_seconds + dt if valid else 0.0
        return self.held_seconds >= 0.5 - 1e-9

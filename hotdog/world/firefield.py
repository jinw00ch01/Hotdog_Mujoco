"""불의 상태 (시뮬레이션 쪽의 참값).

MuJoCo 는 불을 시뮬레이션하지 않으므로 불마다 체력(HP)을 두고 규칙으로 다룬다. 물을 맞으면 HP 가 줄고,
0 이 되면 꺼진다. 보이는 모습(불꽃 갈래 수, 불빛)은 HazardAnimator 가 HP 비율에 맞춰 바꾼다.
로봇은 이 값을 직접 보지 못하고, 인식(hotdog/perception)을 거쳐서만 안다.
"""

from __future__ import annotations

from .hazards import HazardAnimator, Scenario


class FireField:
    def __init__(self, scenario: Scenario, animator: HazardAnimator | None = None):
        self.fires = {f.name: f for f in scenario.fires}
        self.hp = {f.name: float(f.hp) for f in scenario.fires}
        self.hp0 = dict(self.hp)
        self.out_time: dict[str, float] = {}
        self.animator = animator

    def burning(self, name: str) -> bool:
        return self.hp[name] > 0.0

    def level(self, name: str) -> float:
        return max(self.hp[name], 0.0) / self.hp0[name]

    def douse(self, name: str, amount: float, time: float = 0.0) -> bool:
        """HP 를 amount 만큼 줄인다. 이번에 꺼졌으면 True."""
        if not self.burning(name):
            return False
        self.hp[name] -= amount
        if self.animator is not None:
            self.animator.set_level(name, self.level(name))
        if self.hp[name] <= 0.0:
            self.out_time[name] = time
            return True
        return False

    def set_hp(self, name: str, hp: float, time: float = 0.0) -> bool:
        """HP 를 정한다 (물 구슬 시뮬레이션이 계산한 값). 이번에 꺼졌으면 True."""
        was = self.burning(name)
        self.hp[name] = float(hp)
        if self.animator is not None:
            self.animator.set_level(name, self.level(name))
        if was and self.hp[name] <= 0.0:
            self.out_time[name] = time
            return True
        return False

    def reset(self):
        self.hp = dict(self.hp0)
        self.out_time.clear()
        if self.animator is not None:
            for name in self.hp:
                self.animator.set_level(name, 1.0)

    @property
    def remaining(self) -> int:
        return sum(1 for hp in self.hp.values() if hp > 0.0)

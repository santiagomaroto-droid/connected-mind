"""Backwards-compatible planner facade re-exporting the v2.0 HTN Strategic Planner."""

from connected_mind.htn_planner import (
    HTNPlanValidationError,
    HTNStrategicPlanner as StrategicPlanner,
    LLMGoalCompiler,
    MissionPlan,
)

__all__ = ["StrategicPlanner", "MissionPlan", "LLMGoalCompiler", "HTNPlanValidationError"]

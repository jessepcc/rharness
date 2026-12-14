"""A fixture for repeatable demos. External agents can submit any valid Plan."""

from .contracts import Plan, Task

DEMO = Plan(
    goal="Tidy the desk and vacuum the floor",
    tasks=[
        Task(id="desk_cleared", robot="arm_01", skill="sort_blocks"),
        Task(
            id="living_room_clean",
            robot="vacuum_01",
            skill="vacuum_room",
            params={"room": "living_room"},
        ),
        Task(
            id="desk_floor_clean",
            robot="vacuum_01",
            skill="vacuum_room",
            params={"room": "desk"},
            depends_on=["desk_cleared", "living_room_clean"],
        ),
    ],
)

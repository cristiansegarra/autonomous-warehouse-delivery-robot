from warehouse_robot.astar_planner import AStarPlanner


class SafeRoutePlanner(AStarPlanner):

    def __init__(self, config_path, clearance=0.40):

        super().__init__(config_path, clearance)

        locations = self.layout['locations']
        entrances = self.layout['entrances']

        self.west = self.world_to_grid(
            locations['station_a']
        )[0]

        self.east = self.world_to_grid(
            locations['station_b']
        )[0]

        self.center = self.world_to_grid(
            locations['start']
        )[0]

        self.south = self.world_to_grid(
            entrances['south']
        )[1]

        self.north = self.world_to_grid(
            entrances['north']
        )[1]

    def is_free(self, cell, blocked_segments=()):

        i, j = cell

        # Restrict travel to the designated network.

        if not (
            self.west <= i <= self.east
            and self.south <= j <= self.north
        ):

            return False

        vertical_lane = i in (
            self.west,
            self.center,
            self.east
        )

        cross_aisle = j in (
            self.south,
            self.north
        )

        if not vertical_lane and not cross_aisle:

            return False

        # Preserve original obstacle inflation,
        # map boundaries and dynamic blockages.

        return super().is_free(
            cell,
            blocked_segments
        )

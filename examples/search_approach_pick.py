async def main(sdk, apps):
    scan = await apps.run(
        "look_around",
        mode="plan",
        turning="arm",
        ranges=["current"],
        angles_deg=[-19.2, 0, 19.2],
    )
    located = {"found": False, "target": None}
    region = {"found": False, "target": None}
    region_view = None
    for index in range(3):
        if located["found"] or not scan["has_more_views"]:
            break
        scan = await apps.run("look_around", mode="step", plan_id=scan["id"])
        located = await apps.run(
            "locate_block", color="red", observation=scan["last_view"]
        )
        if not region["found"]:
            region = await apps.run("locate_region", observation=scan["last_view"])
            if region["found"]:
                region_view = scan["last_view"]
    scan = await apps.run("look_around", mode="finish", plan_id=scan["id"])
    if located["found"]:
        located = await apps.run(
            "locate_block", color="red", observation=scan["last_view"]
        )
    if not located["found"]:
        scan = await apps.run(
            "look_around",
            mode="plan",
            turning="combined",
            ranges=["middle", "far"],
            angles_deg=[0, 90, 180, -90],
        )
        located = {"found": False, "target": None}
        for index in range(8):
            if located["found"] or not scan["has_more_views"]:
                break
            scan = await apps.run("look_around", mode="step", plan_id=scan["id"])
            located = await apps.run(
                "locate_block", color="red", observation=scan["last_view"]
            )
            if not region["found"]:
                region = await apps.run("locate_region", observation=scan["last_view"])
                if region["found"]:
                    region_view = scan["last_view"]
        scan = await apps.run("look_around", mode="finish", plan_id=scan["id"])
        if located["found"]:
            located = await apps.run(
                "locate_block", color="red", observation=scan["last_view"]
            )
    if not located["found"]:
        return {"status": "block_not_found", "observation": scan}
    model = await sdk.robot.get_model()
    position = located["target"]["position_m"]
    projected = await sdk.robot.frame_project_xy(
        [position, [0.20, 0.0, position[2]]], model.base_frame, model.chassis_frame
    )
    xy = projected.points_xy_m
    yaw = math.atan2(xy[0][1], xy[0][0]) - math.atan2(xy[1][1], xy[1][0])
    front = await apps.run("look_around", ranges="far", angles_deg=[0], restore=False)
    if not region["found"]:
        region = await apps.run("locate_region", observation=front["last_view"])
        if region["found"]:
            region_view = front["last_view"]
    turning = await sdk.robot.base_rotate_by(angle_rad=yaw)
    dx = math.cos(yaw) * xy[0][0] + math.sin(yaw) * xy[0][1] - xy[1][0]
    dy = -math.sin(yaw) * xy[0][0] + math.cos(yaw) * xy[0][1] - xy[1][1]
    movement = await sdk.robot.base_navigate_by(dx_m=dx, dy_m=dy)
    workspace = await apps.run(
        "look_around", ranges="near", angles_deg=[0], restore=False
    )
    if not region["found"]:
        region = await apps.run("locate_region", observation=workspace["last_view"])
        if region["found"]:
            region_view = workspace["last_view"]
    located = await apps.run(
        "locate_block", color="red", observation=workspace["last_view"]
    )
    if not located["found"]:
        return {"status": "block_not_found_after_move", "observation": scan}
    grasp = await apps.run("pick_block", target=located["target"], lift_m=0.0)
    for attempt in range(3):
        if not grasp["needs_relocalization"]:
            break
        located = await apps.run("locate_block", color="red")
        if not located["found"]:
            return {"status": "block_not_found_after_adjustment"}
        grasp = await apps.run("pick_block", target=located["target"], lift_m=0.0)
    if grasp["needs_relocalization"]:
        return {
            "status": "needs_relocalization",
            "grasp": grasp,
            "yellow_region": region,
            "yellow_region_observation": region_view,
        }
    if region["found"]:
        region = await apps.run("locate_region", observation=region_view)
    return {
        "yellow_region": region,
        "yellow_region_observation": region_view,
        "status": "sequence_completed",
        "observation": scan,
        "movement": movement,
        "grasp": grasp,
        "grasp_verified": False,
    }

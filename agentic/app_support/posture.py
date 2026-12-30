"""The device default arm preset excludes the independently controlled gripper."""


def default_arm():
    return {"1": 500, "2": 725, "3": 50, "4": 150, "5": 500}

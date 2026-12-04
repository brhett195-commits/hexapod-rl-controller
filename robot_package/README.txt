The trained walking policy for the hexapod, exported from my simulator. The app loads it from here.

policy.onnx                  the trained policy
motion.json                  the walking motion the policy corrects
robot_config.json            joint order, limits and the servo map
golden_test.json             simulator recording the phone's code must reproduce
reference_controller.py      the exact control loop, for reference (numpy + onnxruntime)
verify_golden.py             replays the recording through that loop

Before the robot walks: check every servo direction on the jog screen with the feet off the ground.

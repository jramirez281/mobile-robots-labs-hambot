#Lab 4 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot()
try:
    # Show every landmark the camera sees, so you can compare hues.
    for lm in bot.camera.find_landmarks():
        print(f"h={lm.h} s={lm.s} v={lm.v} x={lm.x} w={lm.width}")

    lm = bot.find_landmark("yellow")
    if lm is None:
        print("yellow not found")
    else:
        print(lm.x, lm.h)
finally:
    bot.disconnect_robot()

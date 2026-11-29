#Lab 4 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot(camera=True)

try:
    result = bot.localize()
    print("returned:", result)
finally:
    bot.disconnect_robot()

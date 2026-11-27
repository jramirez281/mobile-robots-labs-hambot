#Lab 4 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot()

try:
    lm = bot.find_landmark("yellow")
    print(lm.x)
    print(lm.h)
finally:
    bot.disconnect_robot()

#Lab 5 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot(camera=False)

WALLS = {frozenset(p) for p in [(2,3), (3,4), (1,5), (5,6), (7,11), (10,14), (12,16)]}

try:
finally:
    bot.disconnect_robot()

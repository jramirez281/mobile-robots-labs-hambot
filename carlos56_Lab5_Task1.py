#Lab 5 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot(camera=False)

WALLS = {frozenset(p) for p in [(2,3), (3,4), (1,5), (5,6), (7,11), (10,14), (12,16)]}

def cellnum_to_rowcol(cell):
    row = (cell - 1) // 4
    col = (cell - 1) % 4
    return (row, col)

def rowcol_to_cellnum(row, col):
    cellnum = row * 4 + col + 1
    return cellnum

def find_neighbors(cell):
    row, col = cellnum_to_rowcol(cell)
    neighbors = []
    #check to the north, east, south, and west
    #north neighbor
    if row - 1 >= 0 and row - 1 < 3:
        northcell = rowcol_to_cellnum(row-1,col)
        if frozenset((cell, northcell)) not in WALLS:
            neighbors.append(northcell)
    #east neighbor
    if col + 1 > 0 and col + 1 <= 3:
        eastcell = rowcol_to_cellnum(row,col+1)
        if frozenset((cell, eastcell)) not in WALLS:
            neighbors.append(eastcell)
    #south neighbor
    if row + 1 > 0 and row + 1 <= 3:
        southcell = rowcol_to_cellnum(row+1,col)
        if frozenset((cell, southcell)) not in WALLS:
            neighbors.append(southcell)
    #west neighbor
    if col - 1 >= 0 and col - 1 < 3:
        westcell = rowcol_to_cellnum(row,col-1)
        if frozenset((cell, westcell)) not in WALLS:
            neighbors.append(westcell)

    return neighbors

try:
    pass
finally:
    bot.disconnect_robot()

#Lab 5 Task 1 Code
#Authored by Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
import time
from carlos56_MyRobot import MyRobot

bot = MyRobot(camera=False)

#blocked edge set for storing where the walls are located
WALLS = {frozenset(p) for p in [(2,3), (3,4), (1,5), (5,6), (7,11), (10,14), (12,16)]}

#helper function for converting a cell number to a row and column tuple
def cellnum_to_rowcol(cell):
    row = (cell - 1) // 4
    col = (cell - 1) % 4
    return (row, col)

#helper function for converting a row and column to a cell number
def rowcol_to_cellnum(row, col):
    cellnum = row * 4 + col + 1
    return cellnum

#helper function for finding neighbors of a particular cell within the confines of the 4x4 maze
#if a wall is present, that cell is not a neighbor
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

#convert a path list to a list of cardinal directions
def path_to_directions(path):
    directions = []
    for i in range(len(path)-1):
        curr_cell = path[i]
        next_cell = path[i+1]
        curr_row, curr_col = cellnum_to_rowcol(curr_cell)
        next_row, next_col = cellnum_to_rowcol(next_cell)
        if curr_row - next_row == 1:
            directions.append("N")
        elif curr_row - next_row == -1:
            directions.append("S")
        elif curr_col - next_col == 1:
            directions.append("W")
        elif curr_col - next_col == -1:
            directions.append("E")
    return directions

#convert a list of cardinal directions to movement for the robot
def directions_to_movement(directions):
    for direction in directions:
        current = bot.get_heading(blocking=True)
        if direction == "N":
            target = 90
        elif direction == "E":
            target = 0
        elif direction == "S":
            target = 270
        elif direction == "W":
            target = 180
        delta = ((target - current + 180) % 360) - 180
        bot.rotate_imu(delta)
        if not bot.move_one_cell():
            print("Move failed, stopping")
            return

try:
    #start cell and goal cell are inputted by user, so robot immediately knows where it is located
    #robot is assumed to start facing north
    print("Enter start cell:")
    startcell = int(input())
    while startcell > 16 or startcell < 1:
        print("Invalid start cell, input cell between 1 and 16")
        startcell = int(input())

    print("Enter goal cell:")
    goalcell = int(input())
    while goalcell > 16 or goalcell < 1:
        print("Invalid goal cell, input cell between 1 and 16")
        goalcell = int(input())

    #if robot is already at goal cell, print current cell and a path of length 0
    if goalcell == startcell:
        row, col = cellnum_to_rowcol(startcell)
        print("Path:", f"[({row},{col})]")
        print("Path length: 0")
    #if robot is not at goal cell, continue with the driver logic
    else:
        #BFS is the chosen algorithm for this path finder
        #parents dictionary maps each reached cell to the cell it was reached from
        #used to rebuild the path from goal to start
        parents = {startcell:None}
        #queue stores cells that were found but not yet expanded
        queue = [startcell]
        #i stores the index of the next cell to process
        i = 0
        #breadth first search from the start cell
        #each pass takes the next cell from the queue, stops if that cell is the goal,
        #and otherwise records and queues any neighbors not seen before. Cells are processed
        #in the order they are found, so the first route to each cell is the shortest one
        while i < len(queue):
            cell = queue[i]
            #goal reached, parents already holds the path
            if cell == goalcell:
                break
            for neighbor in find_neighbors(cell):
                if neighbor not in parents:
                    parents[neighbor] = cell
                    queue.append(neighbor)
            i += 1

        #a route exists
        if goalcell in parents:
            path = []
            cell = goalcell
            while cell is not None:
                #construct path from goal to start by following 
                #chain present in parents dictionary
                path.append(cell)
                cell = parents[cell]
            #reverse path list so first cell is startcell and last is the goal
            path.reverse()
            #print path and path length in a nice format for demonstration purposes
            path_str = "["
            for cell in path:
                r, c = cellnum_to_rowcol(cell)
                path_str += f"({r},{c})"
                if cell != goalcell:
                    path_str += "->"
            path_str += "]"
            print("Path:", path_str)
            print("Path length:", len(path)-1)
            #convert path into series of directions for the robot to follow
            directions = path_to_directions(path)
            print("Directions:", directions)
            #robot now follows the directions
            directions_to_movement(directions)

        else:
            print("No path exists")
finally:
    bot.disconnect_robot()

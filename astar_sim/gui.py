import tkinter as tk
from turtle import RawTurtle
from tkinter import filedialog
from tkinter import messagebox
from math import sqrt
from astar import getPath
from build_map import buildMap, cell_to_world, getSize, getMapConfig
import yaml

map = None
MAP_HEIGHT = 400
MAP_WIDTH = 500
goal = (-1, -1)
start = (0, 0)
waiting_for_click = False
canvas_width = 1000
canvas_height = 500

def promptError(msg):
    '''Show an error message in a tkinter messagebox'''
    tk.messagebox.showinfo(title="Error!", message=msg)

def drawEmpty():
    turtle.up()
    turtle.fd(1)
    turtle.down()
    return
def drawFilled():
    turtle.fd(1)
    return
def drawStart():
    turtle.fillcolor("red")
    draw_centered_circle(5)
    turtle.fillcolor("black")
def drawGoal():
    turtle.fillcolor("green")
    draw_centered_circle(5)
    turtle.fillcolor("black")
def draw_centered_circle(radius):
    turtle.up()
    turtle.bk(radius)
    turtle.down()
    turtle.rt(90)

    turtle.begin_fill()
    turtle.circle(radius)
    turtle.end_fill()

    turtle.lt(90)
    turtle.up()
    turtle.fd(radius)
    turtle.down()

def drawMap():
    if map is None:
        promptError("Please select a file.")
        return

    turtle.up()
    turtle.clear()
    turtle.home()
    turtle.setpos(-MAP_WIDTH/2, MAP_HEIGHT/2)
    turtle.down()
    turtle.rt(90)

    #turtle.ht()
    turtle.speed(10)
    for j in range(MAP_WIDTH):
        for i in range (MAP_HEIGHT):
            if (map[i][j] == '0'):
                drawEmpty()
            if (map[i][j] == '1'):
                drawFilled()
            if(map[i][j] == 'S'):
                global start
                start = (i, j)
                drawStart()
            if(map[i][j] == 'G'):
                global goal
                goal = (i, j)
                drawGoal()
        turtle.up()
        turtle.bk(MAP_HEIGHT)
        turtle.lt(90)
        turtle.fd(1)
        turtle.rt(90)
        turtle.down()
    for i in range (2):
        turtle.fd(MAP_HEIGHT)
        turtle.rt(90)
        turtle.fd(MAP_WIDTH)
        turtle.rt(90)
    #turtle.st()
    turtle.screen.update()

def browseImage():
    '''Browse .yaml files from ../scenarios'''
    global mapFileName
    # mapFileName = 'map_big.txt'
    mapFileName = filedialog.askopenfilename(initialdir = "../scenarios",
        title = "Select a file",
        filetypes = (("Text files ", "*yaml*"),
                    ("All files", "*.*")) )
    fileName.configure(text=mapFileName)

    buildMap(yamlFileName=mapFileName)

    with open("map_big.txt", "r") as f:
        global map, MAP_HEIGHT, MAP_WIDTH, goal
        map = [list ( line.strip() ) for line in f if line.strip()]
        if len(map) == 0:
            promptError("Map is empty!")
            return
        MAP_HEIGHT = len(map)
        MAP_WIDTH = len(map[0])
        goal = (MAP_HEIGHT-1, MAP_WIDTH-1)
        for i in range (0, MAP_HEIGHT, 1):
            if (len(map[i]) != MAP_WIDTH):
                promptError("Map rows aren't of the same length!")
                return

def turtleGoTo(i, j, penup=False):
    if penup:
        turtle.up()
    turtle.setpos(-MAP_WIDTH/2 + j, 
                MAP_HEIGHT/2 - i)
    turtle.down()

def path_to_real(path, corner, map_size):
    real_world_path = []

    for point in path:
        real_world_path.append(list(cell_to_world(point, corner, map_size)))
    return real_world_path

def calculatePath():
    '''Calculates and draws the path from getPath('map_big.txt') on the canvas.
        Also, dups the path to a yaml file path.yaml, which is used by
        astar_mission node later. 
    '''
    print("Drawing the path...")
    path = getPath('map_big.txt')
    turtle.width(5)
    turtle.color("blue")
    turtle.up()
    for node in path:
        turtleGoTo(node[0], node[1])
        turtle.screen.update()
        turtle.down()
    turtle.width(1)
    turtle.color("black")
    print("Path drawing finished! Dumping to yaml...")

    # dump to path.yaml

    map_size, corner = getSize(getMapConfig(mapFileName))
    real_world_path = path_to_real(path, corner, map_size)
    #print(f'Real world path: {real_world_path}')

    with open("path.yaml", "w", encoding="utf-8") as path_file:
        yaml.safe_dump(real_world_path, path_file, sort_keys=False)
    print("Real world path dumped to yaml successfully!")

def pickGoal():
    '''Initiates the new goal pick'''
    global waiting_for_click
    waiting_for_click = 1
    print("Pick the new goal!")
    canvas.config(cursor="hand1")
def pickStart():
    '''Initiates the new start pick'''
    global waiting_for_click
    waiting_for_click = 2
    print("Pick the new start!")
    canvas.config(cursor="hand1")

def alter_yaml_start_and_goal(start, goal):
    '''start and goal -> map row and column'''
    print("Updating start and goal positions in yaml...")

    config = getMapConfig(mapFileName)
    map_size, corner = getSize(config)
    real_start = cell_to_world(start, corner, map_size)
    real_goal = cell_to_world(goal, corner, map_size)

    config["tether"]["object"]["x"] = real_start[0]
    config["tether"]["object"]["y"] = real_start[1]
    config["tether"]["goal"]["x"] = real_goal[0]
    config["tether"]["goal"]["y"] = real_goal[1]
    with open(mapFileName, "w") as yaml_world:
        yaml.safe_dump(config, yaml_world, sort_keys=False)
    print("Start and goal positions updated successfully.")

def on_canvas_click(event):
    '''Terminates the new goal/start pick'''
    global waiting_for_click

    # pick goal
    if waiting_for_click > 0:
        print("waiting_for_click is True")
        if map is None:
            promptError("Please select a file.")
            return

        global canvas_width, canvas_height

        top_left_y = (canvas_width / 2) - (MAP_WIDTH/2)
        top_left_x = (canvas_height / 2) - (MAP_HEIGHT/2)

        i = int(event.y - top_left_x)
        j = int(event.x - top_left_y)

        if waiting_for_click == 1:
            global goal
            map[goal[0]][goal[1]] = '0'
            goal = (i, j)
            map[goal[0]][goal[1]] = 'G'
            print(f"New start picked: {goal}")
            turtleGoTo(i, j, penup=True)
            drawGoal()
        elif waiting_for_click == 2:
            global start
            map[start[0]][start[1]] = '0'
            start = (i, j)
            map[start[0]][start[1]] = 'S'
            print(f"New goal picked: {start}")
            turtleGoTo(i, j, penup=True)
            drawStart()

        waiting_for_click = False
        canvas.config(cursor="")
        alter_yaml_start_and_goal(start, goal)
        buildMap(height=MAP_HEIGHT, width=MAP_WIDTH, start=start, goal=goal)

def main():
    global root, canvas, turtle, canvas_width, canvas_height
    root = tk.Tk()
    root.title("A* path finder simulation")

    global fileName, turtle, canvas
    fileName = tk.Label(root, text="- Choose a map -", width=100, borderwidth=1, relief="sunken")
    fileName.grid(row=0, column=0, columnspan=3)
    tk.Button(root, text="Browse image", width=25, command=browseImage).grid(row=1, column=0)
    tk.Button(root, text="Draw map", width=25, command=drawMap).grid(row=2, column=0)
    tk.Button(root, text="Calculate path", width=25, command=calculatePath).grid(row=3, column=0)
    canvas = tk.Canvas(root, width = canvas_width, height = canvas_height)
    canvas.grid(row=4, column=0, columnspan=3)
    tk.Button(root, text="Pick new goal", width=25, command=pickGoal).grid(row=1, column=2)
    tk.Button(root, text="Pick new start", width=25, command=pickStart).grid(row=2, column=2)
    
    turtle = RawTurtle(canvas)
    turtle.screen.tracer(0)
    
    canvas.bind("<Button-1>", on_canvas_click)

    root.mainloop()

if __name__ == "__main__":
    main()
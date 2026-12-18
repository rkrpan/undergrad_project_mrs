""""The resolution is 1 square == 4m / 500 squares == 8mm"""
import tkinter as tk
from turtle import RawTurtle
from tkinter import filedialog
from tkinter import messagebox
from math import sqrt
import yaml

from drawing import Drawer
from astar import getPath
from build_map import buildMap, cell_to_world, getSize, getMapConfig, path_to_real

class Gui():

    def __init__(self):
        # CONFIG ------------------------------------------------
        self.map = None
        self.MAP_HEIGHT = 500
        self.MAP_WIDTH = 500
        self.goal = (-1, -1)
        self.start = (0, 0)
        self.waiting_for_click = False
        self.canvas_width = 1000
        self.canvas_height = 550
        # --------------------------------------------------------

        self.root = tk.Tk()
        self.root.title("A* path finder simulation")

        self.fileName = tk.Label(self.root, text="- Choose a map -", width=100, borderwidth=1, relief="sunken")
        self.fileName.grid(row=0, column=0, columnspan=3)
        tk.Button(self.root, width=25, text="Browse image", command=self.browseImage,    activebackground="skyblue").grid(row=1, column=0)
        tk.Button(self.root, width=25, text="Draw map", command=self.drawMap,            activebackground="skyblue").grid(row=2, column=0)
        tk.Button(self.root, width=25, text="Calculate path", command=self.calculatePath, activebackground="skyblue").grid(row=3, column=0)
        self.canvas = tk.Canvas(self.root, width = self.canvas_width, height = self.canvas_height)
        self.canvas.grid(row=4, column=0, columnspan=3)
        tk.Button(self.root, width=25, text="Pick new goal", command=self.pickGoal,      activebackground="palegreen", bg="green").grid(row=1, column=2)
        tk.Button(self.root, width=25, text="Pick new start", command=self.pickStart,    activebackground="red", bg="maroon").grid(row=2, column=2)
        tk.Button(self.root, width=25, text="Done", command=self.closeGui,               activebackground="gray").grid(row=3, column=2)

        self.turtle = RawTurtle(self.canvas)
        self.turtle.screen.tracer(0)
        self.drawer = Drawer(self.turtle)

        self.canvas.bind("<Button-1>", self.on_canvas_click)

        self.root.mainloop()

    def promptError(self, msg):
        '''Show an error message in a tkinter messagebox'''
        tk.messagebox.showinfo(title="Error!", message=msg)


    def drawMap(self):
            if self.map is None:
                self.promptError("Please select a file.")
                return
    
            self.turtle.up()
            self.turtle.clear()
            self.turtle.home()
            self.turtle.setpos(-self.MAP_WIDTH/2, self.MAP_HEIGHT/2)
            self.turtle.down()
            self.turtle.rt(90)
    
            #turtle.ht()
            self.turtle.speed(10)
            for j in range(self.MAP_WIDTH):
                for i in range (self.MAP_HEIGHT):
                    match self.map[i][j]:
                        case '0':
                            self.drawer.drawEmpty()
                        case '1':
                            self.drawer.drawFilled()
                        case 'S':
                            self.start = (i, j)
                            self.drawer.drawStart()
                        case 'G':
                            self.goal = (i, j)
                            self.drawer.drawGoal()
                        case '2':
                            self.drawer.drawObstacleBoundary()
                self.turtle.up()
                self.turtle.bk(self.MAP_HEIGHT)
                self.turtle.lt(90)
                self.turtle.fd(1)
                self.turtle.rt(90)
                self.turtle.down()
            for i in range (2):
                self.turtle.fd(self.MAP_HEIGHT)
                self.turtle.rt(90)
                self.turtle.fd(self.MAP_WIDTH)
                self.turtle.rt(90)
            #turtle.st()
            self.turtle.screen.update()
    
    def closeGui(self):
        self.root.destroy()


    # TODO change initialdir
    def browseImage(self):
        '''Browse .yaml files from ../scenarios'''
        # mapFileName = 'map_big.txt'
        self.mapFileName = filedialog.askopenfilename(initialdir = "../scenarios",
            title = "Select a file",
            filetypes = (("Text files ", "*yaml*"),
                        ("All files", "*.*")) )
        self.fileName.configure(text=self.mapFileName)

        buildMap(yamlFileName=self.mapFileName)

        with open("map_big.txt", "r") as f:
            self.map = [list ( line.strip() ) for line in f if line.strip()]
            if len(self.map) == 0:
                self.promptError("Map is empty!")
                return
            self.MAP_HEIGHT = len(self.map)
            self.MAP_WIDTH = len(self.map[0])
            self.goal = (self.MAP_HEIGHT-1, self.MAP_WIDTH-1)
            for i in range (0, self.MAP_HEIGHT, 1):
                if (len(self.map[i]) != self.MAP_WIDTH):
                    self.promptError("Map rows aren't of the same length!")
                    return

    def turtleGoTo(self, i, j, penup=False):
        if penup:
            self.turtle.up()
        self.turtle.setpos(-self.MAP_WIDTH/2 + j, 
                    self.MAP_HEIGHT/2 - i)
        self.turtle.down()

    def calculatePath(self):
        '''Calculates and draws the path from getPath('map_big.txt') on the canvas.
            Also, dups the path to a yaml file path.yaml, which is used by
            astar_mission node later. 
        '''
        print("Drawing the path...")
        path = getPath('map_big.txt')
        self.turtle.width(5)
        self.turtle.color("blue")
        self.turtle.up()
        for node in path:
            self.turtleGoTo(node[0], node[1])
            self.turtle.screen.update()
            self.turtle.down()
        self.turtle.width(1)
        self.turtle.color("black")
        print("Path drawing finished! Dumping to yaml...")

        # dump to path.yaml

        map_size, corner = getSize(getMapConfig(self.mapFileName))
        real_world_path = path_to_real(path, corner, map_size)
        #print(f'Real world path: {real_world_path}')

        with open("path.yaml", "w", encoding="utf-8") as path_file:
            yaml.safe_dump(real_world_path, path_file, sort_keys=False)
        print("Real world path dumped to yaml successfully!")

    def pickGoal(self):
        '''Initiates the new goal pick'''
        self.waiting_for_click = 1
        print("Pick the new goal!")
        self.canvas.config(cursor="hand1")

    def pickStart(self):
        '''Initiates the new start pick'''
        self.waiting_for_click = 2
        print("Pick the new start!")
        self.canvas.config(cursor="hand1")

    def alter_yaml_start_and_goal(self, start, goal):
        '''start and goal -> map row and column'''
        print("Updating start and goal positions in yaml...")

        config = getMapConfig(self.mapFileName)
        map_size, corner = getSize(config)
        real_start = cell_to_world(start, corner, map_size)
        real_goal = cell_to_world(goal, corner, map_size)

        config["tether"]["object"]["x"] = real_start[0]
        config["tether"]["object"]["y"] = real_start[1]
        config["tether"]["goal"]["x"] = real_goal[0]
        config["tether"]["goal"]["y"] = real_goal[1]
        with open(self.mapFileName, "w") as yaml_world:
            config_without_corners = config
            config_without_corners["corners"] = None
            yaml.safe_dump(config_without_corners, yaml_world, sort_keys=False)
        print("Start and goal positions updated successfully.")

    def on_canvas_click(self, event):
        '''Terminates the new goal/start pick'''

        # pick goal
        if self.waiting_for_click > 0:
            print("waiting_for_click is True")
            if self.map is None:
                self.promptError("Please select a file.")
                return

            top_left_y = (self.canvas_width / 2) - (self.MAP_WIDTH/2)
            top_left_x = (self.canvas_height / 2) - (self.MAP_HEIGHT/2)

            i = int(event.y - top_left_x)
            j = int(event.x - top_left_y)

            if self.waiting_for_click == 1:
                self.map[self.goal[0]][self.goal[1]] = '0'
                self.goal = (i, j)
                self.map[self.goal[0]][self.goal[1]] = 'G'
                print(f"New start picked: {self.goal}")
                self.turtleGoTo(i, j, penup=True)
                self.drawer.drawGoal()
            elif self.waiting_for_click == 2:
                self.map[self.start[0]][self.start[1]] = '0'
                self.start = (i, j)
                self.map[self.start[0]][self.start[1]] = 'S'
                print(f"New goal picked: {self.start}")
                self.turtleGoTo(i, j, penup=True)
                self.drawer.drawStart()

            self.waiting_for_click = False
            self.canvas.config(cursor="")
            self.alter_yaml_start_and_goal(self.start, self.goal)
            buildMap(height=self.MAP_HEIGHT, width=self.MAP_WIDTH, start=self.start, goal=self.goal, yamlFileName=self.mapFileName)

def main():
    Gui()

if __name__ == "__main__":
    main()
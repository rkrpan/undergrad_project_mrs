"""Here are all the drawing functions that don't use the map.

turtle.setpos(...) is in gui.py
"""
import turtle

class Drawer():
    def __init__(self, turtle: turtle.RawTurtle):
        self.turtle = turtle

    def drawEmpty(self):
        self.turtle.up()
        self.turtle.fd(1)
        self.turtle.down()
        return

    def drawFilled(self):
        self.turtle.fd(1)
        return

    def drawStart(self):
        self.turtle.fillcolor("red")
        self.draw_centered_circle(5)
        self.turtle.fillcolor("black")

    def drawGoal(self):
        self.turtle.fillcolor("green")
        self.draw_centered_circle(5)
        self.turtle.fillcolor("black")

    def drawObstacleBoundary(self):
        old_color = self.turtle.color()
        self.turtle.color("blue")
        self.turtle.fd(1)
        self.turtle.color(old_color[0])

    def draw_centered_circle(self, radius):
        self.turtle.up()
        self.turtle.bk(radius)
        self.turtle.down()
        self.turtle.rt(90)

        self.turtle.begin_fill()
        self.turtle.circle(radius)
        self.turtle.end_fill()

        self.turtle.lt(90)
        self.turtle.up()
        self.turtle.fd(radius)
        self.turtle.down()
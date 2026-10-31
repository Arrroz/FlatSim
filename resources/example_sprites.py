from pyglet import shapes
from graphics import shapes_sprite

def leg_link(length=0.4, width=0.2, target=None):
    rectangle_length = length
    rectangle_width = (width*0.75)
    circle_radius = (width/2)

    rectangle = shapes.Rectangle(0, 0, rectangle_length, rectangle_width, color=(150, 0, 0))
    circle1 = shapes.Circle(0, 0, circle_radius, color=(100, 0, 200))
    circle2 = shapes.Circle(0, 0, circle_radius, color=(100, 0, 200))

    rectangle.anchor_position = (rectangle_length/2, rectangle_width/2)
    circle1.anchor_position = (rectangle_length/2, 0)
    circle2.anchor_position = (-rectangle_length/2, 0)

    return shapes_sprite.Sprite([rectangle, circle1, circle2], target=target)

def rectangle(width=1, height=0.3, color=(50, 100, 150), target=None):
    rectangle = shapes.Rectangle(0, 0, width, height, color=color)
    rectangle.anchor_position = (width/2, height/2)
    
    return shapes_sprite.Sprite([rectangle], target=target)

def robot_body(width=1, height=0.3, color=(50, 100, 150), target=None):
    rectangle = shapes.Rectangle(0, 0, width, height, color=color)
    dot = shapes.Circle(0, 0, 0.025, color=(150, 0, 0))
    dash = shapes.Rectangle(0, 0, 0.05, 0.02, color=(150, 0, 0))

    rectangle.anchor_position = (width/2, height/2)
    dash.anchor_position = (0, 0.01)

    return shapes_sprite.Sprite([rectangle, dot, dash], target=target)

def circle(radius=0.15, target=None):
    c = shapes.Circle(0, 0, radius, color=(100, 0, 200))
    c.anchor_position = (0, 0)
    return shapes_sprite.Sprite([c], target=target)

def wheel(radius=0.15, target=None):
    line_length = 1.5*radius
    line_width = 0.1*radius
    
    circle = shapes.Circle(0, 0, radius, color=(100, 0, 200))
    line1 = shapes.Rectangle(0, 0, line_width, line_length, color=(150, 0, 0))
    line2 = shapes.Rectangle(0, 0, line_length, line_width, color=(150, 0, 0))

    circle.anchor_position = (0, 0)
    line1.anchor_position = (line_width/2, line_length/2)
    line2.anchor_position = (line_length/2, line_width/2)

    return shapes_sprite.Sprite([circle, line1, line2], target=target)

def arrow(length=1, target=None):
    triangle_base = 0.1
    triangle_height = 0.1
    rectangle_length = max(length-triangle_height, 0)
    rectangle_width = triangle_base * 0.3

    rectangle = shapes.Rectangle(0, 0, rectangle_length, rectangle_width,
                                 color=(50, 200, 50))
    triangle = shapes.Triangle(0, 0, 0, triangle_base, triangle_height, triangle_base/2, 
                               color=(50, 200, 50))

    rectangle.anchor_position = (0, rectangle_width/2)
    triangle.anchor_position = (-rectangle_length, triangle_base/2)

    return shapes_sprite.Sprite([rectangle, triangle], target=target)

def point(target=None):
    c = shapes.Circle(0, 0, 0.025, color=(200, 0, 0))
    return shapes_sprite.Sprite([c], target=target)

def collision(target=None):
    n = shapes.Rectangle(0, 0, 0.015, 0.02, color=(0, 150, 0))
    p = shapes.Circle(0, 0, 0.025, color=(200, 0, 0))
    
    n.anchor_position = (0, 0.01)

    return shapes_sprite.Sprite([n, p], target=target)

def reference(target=None):
    p = shapes.Circle(0, 0, 0.025, color=(0, 200, 0))
    a = shapes.Rectangle(0, 0, 0.05, 0.02, color=(0, 200, 0))

    a.anchor_position = (0, 0.01)

    return shapes_sprite.Sprite([p, a], target=target)

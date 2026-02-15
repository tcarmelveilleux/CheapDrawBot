import random
import math
from typing import List, Tuple
import numpy as np

class Turtle:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._heading = 0.0
    self._x = 0.0
    self._y = 0.0
    self._pos_stack = []
    self._paths = []
    self._current_path = []

  def record_position(self) -> None:
    self._current_path.append((self._x, self._y))

  def finish_path(self) -> None:
    if len(self._current_path) == 0:
      return

    self._paths.append(self._current_path)
    self._current_path = []

  def set_position(self, x: float, y: float) -> None:
    self.finish_path()
    self._x = x
    self._y = y

  def set_heading(self, heading_degrees: float) -> None:
    self._heading = heading_degrees

  def forward(self, distance: float) -> None:
    # Add starting point if current path is empty
    if len(self._current_path) == 0:
      self.record_position()

    dx = distance * math.cos(math.radians(self._heading))
    dy = distance * math.sin(math.radians(self._heading))

    self._x += dx
    self._y += dy
    self.record_position()

  def left(self, angle: float) -> None:
    self._heading = (self._heading + angle) % 360.0

  def right(self, angle: float) -> None:
    self._heading = (self._heading - angle) % 360.0

  def push_state(self) -> None:
    self._pos_stack.append((self._x, self._y, self._heading))

  def pop_state(self) -> None:
    x, y, heading = self._pos_stack.pop()
    self.set_position(x, y)
    self.set_heading(heading)

  def get_paths(self) -> List[Tuple[float, float]]:
    # Finish current path statelessly
    self.finish_path()

    return self._paths


class LsystemPlotter:
  def __init__(self) -> None:
    self.distance = 10.0
    self.angle = 30.0
    self.start_angle = 90.0
    self.distance_randomness = 0.0
    self.angle_randomness = 0.0
    self._turtle = Turtle()

  def plot(self, lsystem_result: str) -> List[Tuple[float, float]]:
    self._turtle.reset()
    self._turtle.set_heading(self.start_angle)

    for command in lsystem_result:
      if command == "F":
        self._turtle.forward(self.distance)
      elif command == "+":
        self._turtle.left(self.angle)
      elif command == "-":
        self._turtle.right(self.angle)
      elif command == "[":
        self._turtle.push_state()
      elif command == "]":
        self._turtle.pop_state()
      else:
        # Missing substitutions cause no issue
        pass
        # raise ValueError("Unknown command: '%s' in '%s'" % (command, lsystem_result))

    return self._turtle.get_paths()

  def setup_from_dict(self, config: dict) -> None:
    attribs = ["distance", "angle", "start_angle", "distance_randomness", "angle_randomness"]

    for config_key in config:
      if config_key not in attribs:
        raise KeyError("Unknown config param %s" % config_key)
      setattr(self, config_key, config[config_key])


class LsystemInterpreter:
  def __init__(self) -> None:
    pass

  def execute(self, config):
    axiom = config["axiom"]
    rules = config["rules"]
    generations = config["generations"]

    current_gen = axiom

    for _ in range(generations):
      next_gen = []
      for atom in current_gen:
        if atom in rules:
          next_gen.append(rules[atom])
        else:
          next_gen.append(atom)

      current_gen = "".join(next_gen)

    return current_gen


def main():
  tree = {
    "axiom": "X",
    "rules": {
      "F" : "FF",
      "X" : "F-[[X]+X]+F[+FX]-X"
    },
    "generations": 5,

    "settings": {
      "angle": 22.5
    }
  }

  square = {
    "axiom" : "F+F+F+F",
    "rules" : {},
    "generations": 1,
    "settings": {
      "angle": 90.0
    }
  }

  gosper = {
    "axiom" : "-YF",
    "rules" : {
      "X" : "XFX-YF-YF+FX+FX-YF-YFFX+YF+FXFXYF-FX+YF+FXFX+YF-FXYF-YF-FX+FX+YFYF-",
      "Y" : "+FXFX-YF-YF+FX+FXYF+FX-YFYF-FX-YF+FXYFYF-FX-YFFX+FX+YF-YF-FX+FX+YFY",
    },
    "generations": 3,
    "settings": {
      "angle": 90.0
    }
  }
  config = gosper

  interpreter = LsystemInterpreter()
  lsystem_result = interpreter.execute(config)
  print("L-System result: %s" % lsystem_result)

  plotter = LsystemPlotter()
  plotter.setup_from_dict(config["settings"])
  paths = plotter.plot(lsystem_result)
  for path_idx, path in enumerate(paths):
    print("Path %d" % path_idx)
    for x, y in path:
      print("  (%.3f, %.3f)" % (x, y))

  hpgl = ["IN", "SP1"]
  for path in paths:
    down_path = []
    for point_idx, point in enumerate(path):
      x, y = point

      # Convert from mm to HPGL points
      x = math.floor(x / 0.025)
      y = math.floor(y / 0.025)

      if point_idx == 0:
        hpgl.append("PU%d,%d" % (x, y))
      else:
        down_path.append("%d,%d" % (x, y))

    hpgl.append("PD%s" % ",".join(down_path))

  hpgl.append("SP0")
  hpgl.append("PU0,0")
  hpgl.append("IN")

  with open("output.hpgl","wt+") as outfile:
    hpgl_text = ";".join(hpgl)
    outfile.write(hpgl_text)


if __name__ == "__main__":
  main()
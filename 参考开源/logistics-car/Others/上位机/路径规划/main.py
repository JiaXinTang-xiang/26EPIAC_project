import tkinter as tk

from path_planner.gui import PathPlannerApp
from path_planner.map_config import make_default_map


def main() -> None:
    root = tk.Tk()
    PathPlannerApp(root, make_default_map())
    root.mainloop()


if __name__ == "__main__":
    main()

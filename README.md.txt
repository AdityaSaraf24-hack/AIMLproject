This project implements an A* pathfinding agent capable of navigating a 2D grid and replanning its path when faced with dynamic obstacles.
- Python 3

1.  Make sure all map files (`small.txt`, `medium.txt`, `large.txt`) are in the same folder as `main.py`.

2.  Open a terminal in the project folder.

3.  To run a standard A* search, use the following command structure:
    `python main.py <map_file.txt>`

    **Example:**
    `python main.py small.txt`

4.  To run the dynamic replanning simulation:
    `python main.py <map_file.txt> --simulate`

    **Example:**
    `python main.py medium.txt --simulate`
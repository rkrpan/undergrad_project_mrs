Execution order:

1. gui.py
2. gui.py has a button that calls function run_nodes
3. run_nodes runs:
    - the winch node
    - the (selected?) mission node
    This should run rviz?
4. after the user closes something (rviz?), the program 
    terminates the running nodes
5. the process can be repeated in gui, possibily after 
    changing the map, start/goal points, and maybe something
    else from the GUI.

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
# A-star simulacija

Simulacija klikom na gumb `Browse image` iz odabrane .yaml datoteke prima početnu vrijednost točaka `start` i `goal` te raspored prepreka na mapi. Klikom na gumb `Draw map` ih crta u grafičkom sučelju. Potom se klikom na gumb `Calculate path` u mapu ucrtava optimalni put od točke start do točke goal. Pozicije start i goal moguće je promijeniti klikom na odgovarajući gumb i zatim odabirom nove pozicije klikom na mapu.

## Pokretanje

Za pokretanje simulacije pozicionirati se terminalu u direktorij /astar-sim te pokrenuti naredbu:

```bash
python3 gui.py
```

## Izvoz puta

TODO

Ja sam kopirao ovaj folder astar_sim 18.11.
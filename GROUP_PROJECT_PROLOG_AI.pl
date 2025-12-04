% RURAL ROADS NETWORK PATH-FINDER - PROLOG DATABASE
% FACTS: Road Network Data

/*
  GROUP MEMBERS:
    Neechelo Brown 
    Dawanye Mullings
    Robert Dowe
    Chadrick Atkinson 
*/

/* 
  LEGEND: 
    Road(Source, Destination, Distance_Km, Type, Status)
    Type: paved, unpaved, broken_cisterns, deep_potholes
    Status: open, closed
*/

						% Jamaican Rural Road Network - SAMPLES
road('Mandeville', 'Christiana', 15, paved, open).
road('Christiana', 'Mandeville', 15, paved, open).

road('Christiana', 'Spaldings', 8, unpaved, open).
road('Spaldings', 'Christiana', 8, unpaved, open).

road('Spaldings', 'May Pen', 12, paved, open).
road('May Pen', 'Spaldings', 12, paved, open).

road('May Pen', 'Lionel Town', 10, paved, open).
road('Lionel Town', 'May Pen', 10, paved, open).

road('Mandeville', 'Porus', 18, paved, open).
road('Porus', 'Mandeville', 18, paved, open).

road('Porus', 'Gutters', 7, unpaved, open).
road('Gutters', 'Porus', 7, unpaved, open).

road('Gutters', 'Toll Gate', 9, broken_cisterns, open).
road('Toll Gate', 'Gutters', 9, broken_cisterns, open).

road('Toll Gate', 'May Pen', 14, paved, open).
road('May Pen', 'Toll Gate', 14, paved, open).

road('Christiana', 'Cobbla', 6, deep_potholes, open).
road('Cobbla', 'Christiana', 6, deep_potholes, open).

road('Cobbla', 'Frankfield', 11, unpaved, open).
road('Frankfield', 'Cobbla', 11, unpaved, open).

road('Frankfield', 'May Pen', 8, paved, open).
road('May Pen', 'Frankfield', 8, paved, open).

road('Lionel Town', 'Hayes', 13, paved, closed).
road('Hayes', 'Lionel Town', 13, paved, closed).

road('Hayes', 'Old Harbour', 16, paved, open).
road('Old Harbour', 'Hayes', 16, paved, open).

road('Spaldings', 'Kellits', 10, unpaved, open).
road('Kellits', 'Spaldings', 10, unpaved, open).

road('Kellits', 'Rock River', 5, deep_potholes, open).
road('Rock River', 'Kellits', 5, deep_potholes, open).


						% DYNAMIC PREDICATES - Allows real time modifications 
:- dynamic road/5.
:- dynamic heuristic/3.


						% HEURISTIC VALUES for A* Algorithm

% heuristic(Node, Destination, EstimatedDistance)
% Straight-line distance estimates (in km) to common destinations

heuristic('Mandeville', 'May Pen', 25).
heuristic('Christiana', 'May Pen', 20).
heuristic('Spaldings', 'May Pen', 12).
heuristic('Porus', 'May Pen', 22).
heuristic('Gutters', 'May Pen', 15).
heuristic('Toll Gate', 'May Pen', 14).
heuristic('Cobbla', 'May Pen', 15).
heuristic('Frankfield', 'May Pen', 8).
heuristic('Lionel Town', 'May Pen', 10).
heuristic('Kellits', 'May Pen', 20).
heuristic('Rock River', 'May Pen', 25).

% Default heuristic if not defined
heuristic(_, _, 0).

						% RULES: Road Type Weights and Travel Time Calculations

% road_weight(Type, WeightMultiplier)
% Used to calculate effective distance based on road condition
road_weight(paved, 0.5).
road_weight(unpaved, 2.0).
road_weight(broken_cisterns, 3.5).
road_weight(deep_potholes, 4.5).

% travel_time(Distance, Type, Time_Minutes)
% Calculate travel time based on distance and road type
travel_time(Distance, paved, Time) :-
    Time is Distance * 1.2.  % ~50 km/h average

travel_time(Distance, unpaved, Time) :-
    Time is Distance * 2.0.  % ~30 km/h average

travel_time(Distance, broken_cisterns, Time) :-
    Time is Distance * 3.0.  % ~20 km/h average

travel_time(Distance, deep_potholes, Time) :-
    Time is Distance * 3.5.  % ~17 km/h average


						% RULES: Path Validation Based on Criteria

% valid_road(Source, Dest, Distance, Type, Status, Criteria)
% Check if a road meets the user's criteria

valid_road(Source, Dest, Distance, Type, Status, Criteria) :-
    road(Source, Dest, Distance, Type, Status),
    check_criteria(Type, Status, Criteria).

% check_criteria(Type, Status, Criteria)
% Validate road against user-defined criteria

check_criteria(_, closed, avoid_closed) :- !, fail.
check_criteria(_, _, avoid_closed).

check_criteria(unpaved, _, avoid_unpaved) :- !, fail.
check_criteria(_, _, avoid_unpaved).

check_criteria(broken_cisterns, _, avoid_broken_cisterns) :- !, fail.
check_criteria(_, _, avoid_broken_cisterns).

check_criteria(deep_potholes, _, avoid_deep_potholes) :- !, fail.
check_criteria(_, _, avoid_deep_potholes).

check_criteria(_, _, shortest_distance).
check_criteria(_, _, fastest_route).
check_criteria(_, _, no_restrictions).



						% DIJKSTRA'S ALGORITHM - Shortest Distance


% dijkstra(Start, End, Criteria, Path, TotalDistance)
dijkstra(Start, End, Criteria, Path, TotalDistance) :-
    dijkstra_search([[0, Start, []]], End, Criteria, ReversePath, TotalDistance),
    reverse(ReversePath, Path).

% dijkstra_search(Queue, End, Criteria, Path, Distance)
dijkstra_search([[Distance, Node, Path]|_], Node, _, [Node|Path], Distance).

dijkstra_search([[Distance, Node, Path]|Rest], End, Criteria, FinalPath, FinalDistance) :-
    findall([NewDist, Next, [Node|Path]],
            (valid_road(Node, Next, EdgeDist, Type, _, Criteria),
             \+ member(Next, Path),
             calculate_cost(EdgeDist, Type, Criteria, Cost),
             NewDist is Distance + Cost),
            Neighbors),
    append(Rest, Neighbors, NewQueue),
    sort(NewQueue, SortedQueue),
    dijkstra_search(SortedQueue, End, Criteria, FinalPath, FinalDistance).



						% A star ALGORITHM - Heuristic-based Search

% astar(Start, End, Criteria, Path, TotalDistance)
astar(Start, End, Criteria, Path, TotalDistance) :-
    heuristic(Start, End, H),
    astar_search([[H, 0, Start, []]], End, Criteria, ReversePath, TotalDistance),
    reverse(ReversePath, Path).

% astar_search(Queue, End, Criteria, Path, Distance)
% Queue format: [F, G, Node, Path] where F = G + H
astar_search([[_, G, Node, Path]|_], Node, _, [Node|Path], G).

astar_search([[_, G, Node, Path]|Rest], End, Criteria, FinalPath, FinalDistance) :-
    findall([F, NewG, Next, [Node|Path]],
            (valid_road(Node, Next, EdgeDist, Type, _, Criteria),
             \+ member(Next, Path),
             calculate_cost(EdgeDist, Type, Criteria, Cost),
             NewG is G + Cost,
             heuristic(Next, End, H),
             F is NewG + H),
            Neighbors),
    append(Rest, Neighbors, NewQueue),
    sort(NewQueue, SortedQueue),
    astar_search(SortedQueue, End, Criteria, FinalPath, FinalDistance).


						% BFS (Breadth-First Search) - Simple Path Finding


% bfs(Start, End, Criteria, Path)
bfs(Start, End, Criteria, Path) :-
    bfs_search([[Start]], End, Criteria, ReversePath),
    reverse(ReversePath, Path).

% bfs_search(Queue, End, Criteria, Path)
bfs_search([[End|Path]|_], End, _, [End|Path]).

bfs_search([[Node|Path]|Rest], End, Criteria, FinalPath) :-
    findall([Next, Node|Path],
            (valid_road(Node, Next, _, _, _, Criteria),
             \+ member(Next, [Node|Path])),
            Neighbors),
    append(Rest, Neighbors, NewQueue),
    bfs_search(NewQueue, End, Criteria, FinalPath).



						% DFS (Depth-First Search) - Alternative Path Finding


% dfs(Start, End, Criteria, Path)
dfs(Start, End, Criteria, Path) :-
    dfs_search(Start, End, [Start], Criteria, ReversePath),
    reverse(ReversePath, Path).

% dfs_search(Current, End, Visited, Criteria, Path)
dfs_search(End, End, Visited, _, Visited).

dfs_search(Current, End, Visited, Criteria, Path) :-
    valid_road(Current, Next, _, _, _, Criteria),
    \+ member(Next, Visited),
    dfs_search(Next, End, [Next|Visited], Criteria, Path).



						% HELPER RULES: Cost Calculations

% calculate_cost(Distance, Type, Criteria, Cost)
% Calculate effective cost based on criteria

calculate_cost(Distance, Type, shortest_distance, Cost) :-
    Cost = Distance.

calculate_cost(Distance, Type, fastest_route, Cost) :-
    travel_time(Distance, Type, Cost).

calculate_cost(Distance, Type, _, Cost) :-
    road_weight(Type, Weight),
    Cost is Distance * Weight.



						% UTILITY RULES: Path Analysis

% calculate_total_distance(Path, TotalDistance)
calculate_total_distance([_], 0).
calculate_total_distance([A, B|Rest], TotalDistance) :-
    road(A, B, Distance, _, _),
    calculate_total_distance([B|Rest], RestDistance),
    TotalDistance is Distance + RestDistance.

% calculate_total_time(Path, TotalTime)
calculate_total_time([_], 0).
calculate_total_time([A, B|Rest], TotalTime) :-
    road(A, B, Distance, Type, _),
    travel_time(Distance, Type, Time),
    calculate_total_time([B|Rest], RestTime),
    TotalTime is Time + RestTime.

% path_details(Path, Details)
% Get detailed information about each segment of the path
path_details([_], []).
path_details([A, B|Rest], [[A, B, Distance, Type, Status]|RestDetails]) :-
    road(A, B, Distance, Type, Status),
    path_details([B|Rest], RestDetails).



						% ADMINISTRATIVE RULES: Network Management
% add_road(Source, Dest, Distance, Type, Status)
add_road(Source, Dest, Distance, Type, Status) :-
    assertz(road(Source, Dest, Distance, Type, Status)).

% remove_road(Source, Dest)
remove_road(Source, Dest) :-
    retract(road(Source, Dest, _, _, _)).

% update_road_status(Source, Dest, NewStatus)
update_road_status(Source, Dest, NewStatus) :-
    retract(road(Source, Dest, Distance, Type, _)),
    assertz(road(Source, Dest, Distance, Type, NewStatus)).

% update_road_type(Source, Dest, NewType)
update_road_type(Source, Dest, NewType) :-
    retract(road(Source, Dest, Distance, _, Status)),
    assertz(road(Source, Dest, Distance, NewType, Status)).

% list_all_roads
list_all_roads :-
    road(Source, Dest, Distance, Type, Status),
    format('~w -> ~w: ~w km (~w, ~w)~n', [Source, Dest, Distance, Type, Status]),
    fail.
list_all_roads.

% list_all_locations
list_all_locations :-
    setof(Location, 
          (road(Location, _, _, _, _); road(_, Location, _, _, _)),
          Locations),
    format('Available locations: ~w~n', [Locations]).



						% QUERY RULES: Main Interface Predicates

% find_path(Start, End, Algorithm, Criteria, Path, Distance, Time)
find_path(Start, End, dijkstra, Criteria, Path, Distance, Time) :-
    dijkstra(Start, End, Criteria, Path, Distance),
    calculate_total_time(Path, Time).

find_path(Start, End, astar, Criteria, Path, Distance, Time) :-
    astar(Start, End, Criteria, Path, Distance),
    calculate_total_time(Path, Time).

find_path(Start, End, bfs, Criteria, Path, _, Time) :-
    bfs(Start, End, Criteria, Path),
    calculate_total_distance(Path, Distance),
    calculate_total_time(Path, Time).

find_path(Start, End, dfs, Criteria, Path, _, Time) :-
    dfs(Start, End, Criteria, Path),
    calculate_total_distance(Path, Distance),
    calculate_total_time(Path, Time).
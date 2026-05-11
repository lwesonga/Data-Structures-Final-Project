#lang dssl2

# Final project: Trip Planner

let eight_principles = ["Know your rights.",
"Acknowledge your sources.",
"Protect your work.",
"Avoid suspicion.",
"Do your own work.",
"Never falsify a record or permit another person to do so.",
"Never fabricate data, citations, or experimental results.",
"Always tell the truth when discussing your work with your instructor."]

import cons
import 'project-lib/stack-queue.rkt'
import 'project-lib/graph.rkt'
import 'project-lib/dictionaries.rkt'
import 'project-lib/binheap.rkt'
import sbox_hash

### Basic Types ###

#  - Latitudes and longitudes are numbers:
let Lat?  = num?
let Lon?  = num?

#  - Point-of-interest categories and names are strings:
let Cat?  = str?
let Name? = str?

### Raw Entity Types ###

#  - Raw positions are 2-element vectors with a latitude and a longitude
let RawPos? = TupC[Lat?, Lon?]

#  - Raw road segments are 4-element vectors with the latitude and
#    longitude of their first endpoint, then the latitude and longitude
#    of their second endpoint
let RawSeg? = TupC[Lat?, Lon?, Lat?, Lon?]

#  - Raw points-of-interest are 4-element vectors with a latitude, a
#    longitude, a point-of-interest category, and a name
let RawPOI? = TupC[Lat?, Lon?, Cat?, Name?]

### Contract Helpers ###

# ListC[T] is a list of `T`s (linear time):
let ListC = Cons.ListC
# List of unspecified element type (constant time):
let List? = Cons.list?


interface TRIP_PLANNER:

    # Returns the positions of all the points-of-interest that belong to
    # the given category.
    def locate_all(
            self,
            dst_cat:  Cat?           # point-of-interest category
        )   ->        ListC[RawPos?] # positions of the POIs

    # Returns the shortest route, if any, from the given source position
    # to the point-of-interest with the given name.
    def plan_route(
            self,
            src_lat:  Lat?,          # starting latitude
            src_lon:  Lon?,          # starting longitude
            dst_name: Name?          # name of goal
        )   ->        ListC[RawPos?] # path to goal

    # Finds no more than `n` points-of-interest of the given category
    # nearest to the source position.
    def find_nearby(
            self,
            src_lat:  Lat?,          # starting latitude
            src_lon:  Lon?,          # starting longitude
            dst_cat:  Cat?,          # point-of-interest category
            n:        nat?           # maximum number of results
        )   ->        ListC[RawPOI?] # list of nearby POIs

struct posn:
    let lat
    let lon 
    
struct POI:
    let posn 
    let cat
    let name
    
    
class TripPlanner (TRIP_PLANNER):
    let vertex_map #HashTable -> positions to vertices
    let _reverse_vertex_map # HashTable vertices to positions
    let _graph # map vertices and edges
    let _POI # vector of linkedList going from vertex to the POI struct
    
    
    
    def posn_to_vertex(self, posn):
        return self.vertex_map.get(posn)

    def vertex_to_posn(self, vertex):
        return self._reverse_vertex_map.get(vertex)
        
    def to_raw_POI(self, POI):
        return [POI.posn.lat, POI.posn.lon, POI.cat, POI.name]
      
    def __init__(self, _RawSeg: VecC[RawSeg?], _RawPOI: VecC[RawPOI?]):
        # inittializing HashTables from vertex to positions and vice versa
        self.vertex_map = HashTable (2*_RawSeg.len() + _RawPOI.len(), make_sbox_hash())
        self._reverse_vertex_map = HashTable (2*_RawSeg.len ()+ _RawPOI.len(), make_sbox_hash())
           
        def transform_RawSeg (segment):
            let posn1 = posn (segment[0], segment[1])
            if not self.vertex_map.mem?(posn1):
                self.vertex_map.put(posn1, self.vertex_map.len())
                self._reverse_vertex_map.put(self._reverse_vertex_map.len(), posn1)
        
            let posn2 = posn(segment[2], segment[3])
            if not self.vertex_map.mem?(posn2):
                self.vertex_map.put(posn2, self.vertex_map.len())
                self._reverse_vertex_map.put(self._reverse_vertex_map.len(), posn2)
            
            # return [self.posn_to_vertex(posn1), self.posn_to_vertex(posn2), self.calc_dist (posn1, posn2)]
                
        def transform_RawPOI(poi):
            let posn1 = posn(poi[0], poi[1])
            if not self.vertex_map.mem?(posn1):
                self.vertex_map.put(posn1, self.vertex_map.len())
                self._reverse_vertex_map.put(self._reverse_vertex_map.len(), posn1)
            
            
                
        for segment in _RawSeg:
            transform_RawSeg(segment)
            
        for poi in _RawPOI:
            transform_RawPOI(poi)
            
        # intiialize graphs     
        self._graph = WuGraph(self.vertex_map.len())
        for seg in _RawSeg:
            let posn1 = posn(seg[0], seg[1])
            let posn2 = posn(seg[2], seg[3])
            self._graph.set_edge( self.posn_to_vertex(posn1), self.posn_to_vertex(posn2), calc_dist(posn1,posn2))
                
        # initializing _POI vector of linkedLists     
        self._POI = [None; self.vertex_map.len()]
        for p in _RawPOI:
            let new_POI = POI(posn(p[0], p[1]), p[2], p[3])
            self._POI[self.posn_to_vertex(posn(p[0], p[1]))] = cons(new_POI, self._POI[self.posn_to_vertex(posn(p[0], p[1]))])
  
    def to_raw_posn (self, posn):
        return [posn.lat, posn.lon]
              
    def locate_all(self, dst_cat):
        let output = None
        
        for i in range (self._POI.len()):
            let cur = self._POI[i]
            while cur != None:
                if cur.data.cat == dst_cat:
                    let RawPosn = self.to_raw_posn(self.vertex_to_posn(i))
                    output = cons(RawPosn, output)
                    break
                    
                cur = cur.next
         
        return output
        
    def dijkstra (self, V): 
        let graph = self._graph
        let dist = [inf; graph.len()]
        let pred = [None; graph.len()]
            
        dist [V] = 0
        let todo = BinHeap(graph.len (), λ x, y: x < y)
        let complete = [False; graph.len()]
        todo.insert (V)
        
        while todo.len () != 0:
            V = todo.remove_min()
            let pres = todo.find_min()
            
            if not complete [pres]:
                complete [pres] = True
                
                for u in cons.to_vec (graph.get_adjacent (pres)):
                    let weight = graph.get_edge (pres, u)
                    if dist [pres] + weight < dist[u]:
                        dist[u] = dist[pres] + weight
                        pred[u] = pres
                        
                        todo.insert (u)
            return [dist, pred]
                
        
    def plan_route (self, src_lat, src_lon, dst_name):
        let output = None
        
        let distance_vertex = self.find_POI_vertex(dst_name)
        if distance_vertex:
            let src = self.posn_to_vertex (posn (src_lat, src_lon))
            if src:
                let cur = distance_vertex
                let distance = dijk[0]
                let pred = dijk[1]
                let dijk = self.dijkstra (src)
                
                if distance[cur] != inf:
                    while cur and cur != src:
                        output = cons(self.to_raw_posn(self.vertex_to_posn(cur)), output)
                        cur = pred[cur]
                
                    output = cons(self.to_raw_posn(self.vertex_to_posn(src)), output)
            
        return output
        
                
    def find_nearby (self, src_lat, src_lon, dst_cat, n):
        let output = None
        
        let src = self.posn_to_vertex(posn(src_lat, src_lon))
        let distance = self.dijkstra(src)[0]
        
        let b = BinHeap(self._graph.len(), lambda x, y: distance [x] < distance [y])
        for i in range(self._graph.len()):
            if distance[i] != inf:
                b.insert(i)
            
        let current_vertex = b.find_min()
        b.remove_min()
        
        while current_vertex and n > 0:
            let current_node = self._POI[current_vertex]
            while current_node and n > 0:
                if current_node.data.cat == dst_cat:
                    output = cons(self.to_raw_POI(current_node.data), output)
                    n = n - 1
                    
                let current_node = current_node.next
                    
            if b.len() > 0:
                current_vertex = b.find_min ()
                b.remove_min ()
            else:
                current_vertex = None
            
        return output
     
    def find_POI_vertex(self, name):
        for i in range (self._POI.len()):
            let curr = self._POI[i]
            while curr != None:
                if curr.data.name == name:
                    return i
                    
                curr = curr.next
                
        return None  
        
            
#### ^^^ YOUR CODE HERE

    
def calc_dist (posn1, posn2):
    return (((posn2.lat - posn1.lat) **2) + ((posn2.lon - posn1.lon) **2)).sqrt()  
        
        
def my_first_example():
    return TripPlanner([[0,0, 0,1], [0,0, 1,0]],
                       [[0,0, "bar", "The Empty Bottle"],
                        [0,1, "food", "Pelmeni"]])

test 'My first locate_all test':
    assert my_first_example().locate_all("food") == \
        cons([0,1], None)

test 'My first plan_route test':
   assert my_first_example().plan_route(0, 0, "Pelmeni") == \
       cons([0,0], cons([0,1], None))

test 'My first find_nearby test':
    assert my_first_example().find_nearby(0, 0, "food", 1) == \
        cons([0,1, "food", "Pelmeni"], None)
        
test 'My second plan_route test for an unreachable destination':
   let trip = TripPlanner([[0, 0, 1.5, 0], [1.5, 0, 2.5, 0], [2.5, 0, 3, 0], [4, 0, 5, 0]],
                        [[1.5, 0, 'bank', 'Union'], [3, 0, 'barber', 'Tony'],[5, 0, 'barber', 'Judy']])
   
   let result = trip.plan_route(0, 0, 'Judy')
   assert Cons.to_vec(result) == []

def example_from_handout():
    return TripPlanner([[0,0, 0,1], [0,0, 1,0], [0,1, 1,1], [0,1, 0,2], [0,2, 1,2], [1,0, 1,1], [1,1, 1,2], [1,2, 1,3], [1,3, -0.2,3.3]],
                       [[0,0, "food", "Sandwiches"],
                        [0,1, "food", "Pasta"],
                        [1,1, "bank", "Local Credit Union"],
                        [1,3, "bar", "Bar None"],
                        [1,3, "bar", "H Bar"],
                        [-0.2,3.3, "food", "Burritos"]])
                        
test 'Second find_nearby test for an unreachable POI':
    let trip = TripPlanner(
      [[0, 0, 1.5, 0],
       [1.5, 0, 2.5, 0],
       [2.5, 0, 3, 0],
       [4, 0, 5, 0]],
      [[1.5, 0, 'bank', 'Union'],
       [3, 0, 'barber', 'Tony'],
       [4, 0, 'food', 'Jollibee'],
       [5, 0, 'barber', 'Judy']])
    
    let result = trip.find_nearby(0, 0, 'food', 1)
    assert Cons.to_vec(result) == []    

test 'Third find_nearby test for 2 Relevant POIs, 1 Reachable':
    let trip = TripPlanner(
      [[0, 0, 1.5, 0],
       [1.5, 0, 2.5, 0],
       [2.5, 0, 3, 0],
       [4, 0, 5, 0]],
      [[1.5, 0, 'bank', 'Union'],
       [3, 0, 'barber', 'Tony'],
       [4, 0, 'food', 'Jollibee'],
       [5, 0, 'barber', 'Judy']])
       
    let result = trip.find_nearby(0, 0, 'barber', 2)
    assert Cons.to_vec(result) == [[3, 0, 'barber', 'Tony']]
 
# def example_from_handout():
#     return TripPlanner([[0,0, 0,1], [0,0, 1,0], [0,1, 1,1], [0,1, 0,2], [0,2, 1,2], [1,0, 1,1], [1,1, 1,2], [1,2, 1,3], [1,3, -0.2,3.3]],
#                        [[0,0, "food", "Sandwiches"],
#                         [0,1, "food", "Pasta"],
#                         [1,1, "bank", "Local Credit Union"],
#                         [1,3, "bar", "Bar None"],
#                         [1,3, "bar", "H Bar"],
#                         [-0.2,3.3, "food", "Burritos"]])
           
test "locate_all test":
    let b = example_from_handout
    assert b.locate_all ("bank") == cons ([1,1], None)
    assert b.locate_all ("bar") == cons ([1,3], None)
    assert b.locate_all ("barber") == None

    
test "handout example, find_nearby test":
    let m = example_from_handout()

    assert m.find_nearby(1, 3, "food", 1) == cons([-0.2, 3.3, "food", "Burritos"], None)
    assert m.find_nearby(0, 2, "food", 1) == cons([0, 1, "food", "Pasta"], None)
    
    let r1 = m.find_nearby(0, 2, "food", 2)
    assert r1 == cons([0, 1, "food", "Pasta"], cons([0, 0, "food", "Sandwiches"], None)) or r1 == cons([0, 0, "food", "Sandwiches"], cons([0, 1, "food", "Pasta"], None))
    
    let r2 = Cons.sort(sort_POI, m.find_nearby(0, 2, "food", 3))
    assert r2 == Cons.sort(sort_POI, Cons.from_vec([[0, 1, "food", "Pasta"], [0, 0, "food", "Sandwiches"], [-0.2, 3.3, "food", "Burritos"]]))
    
    let r3 = Cons.sort(sort_POI, m.find_nearby(0, 2, "food", 4))
    assert r3 == Cons.sort(sort_POI, Cons.from_vec([[0, 1, "food", "Pasta"], [0, 0, "food", "Sandwiches"], [-0.2, 3.3, "food", "Burritos"]]))
    
    let r4 = m.find_nearby(0, 2, "bar", 1)
    assert r4 == cons([1, 3, "bar", "Bar None"], None) or r4 == cons([1, 3, "bar", "H Bar"], None)
    
    let r5 = m.find_nearby(0, 2, "bar", 2)
    assert r5 == cons([1, 3, "bar", "Bar None"], cons([1, 3, "bar", "H Bar"], None)) or r5 == cons([1, 3, "bar", "H Bar"], cons([1, 3, "bar", "Bar None"], None))
    
    let r6 = m.find_nearby(0, 2, "bar", 3)
    assert r6 == cons([1, 3, "bar", "Bar None"], cons([1, 3, "bar", "H Bar"], None)) or r5 == cons([1, 3, "bar", "H Bar"], cons([1, 3, "bar", "Bar None"], None))
    
    assert m.find_nearby(0, 2, "school", 5) == None
    
test "handout example, plan_route test":
    let m = example_from_handout()
    
    assert m.plan_route(0, 0, "Sandwiches") == cons([0, 0], None)
    assert m.plan_route(0, 1, "Sandwiches") == cons([0, 1], cons([0, 0], None))
    
    let p = m.plan_route(1, 1, "Sandwiches")
    assert p == cons([1, 1], cons([1, 0], cons([0, 0], None))) or p == cons([1, 1], cons([0, 1], cons([0, 0], None)))
    
    assert m.plan_route(1, 1, "Burritos") == cons([1, 1], cons([1, 2], cons([1, 3], cons([-0.2, 3.3], None))))
    assert m.plan_route(1, 1, "Sushi") == None
    
def sort_POI(m1, m2):
    return m1[3] < m2[3]
    
test "handout example, locate_all test":
    let m = example_from_handout()
    
    assert m.locate_all("food") == Cons.rev(cons([0, 0], cons([0, 1], cons([-0.2, 3.3], None))))
    assert m.locate_all("bank") == cons([1, 1], None)
    assert m.locate_all("bar") == cons([1, 3], None)
    assert m.locate_all("barber") == None
#### ^^^ YOUR CODE HERE

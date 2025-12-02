import sys

import matplotlib.pyplot as plt
from matplotlib.path import Path
import matplotlib.patches as patches
import numpy as np


'''
Set up matplotlib to create a plot with an empty square
'''
def setupPlot():
    fig = plt.figure(num=None, figsize=(5, 5), dpi=120, facecolor='w', edgecolor='k')
    plt.autoscale(False)
    plt.axis('off')
    ax = fig.add_subplot(1,1,1)
    ax.set_axis_off()
    ax.add_patch(patches.Rectangle(
        (0,0),   # (x,y)
        1,          # width
        1,          # height
        fill=False
        ))
    return fig, ax

'''
Make a patch for a single polygon 
'''
def createPolygonPatch(polygon, color):
    verts = []
    codes= []
    for v in range(0, len(polygon)):
        xy = polygon[v]
        verts.append((xy[0]/10., xy[1]/10.))
        if v == 0:
            codes.append(Path.MOVETO)
        else:
            codes.append(Path.LINETO)
    verts.append(verts[0])
    codes.append(Path.CLOSEPOLY)
    path = Path(verts, codes)
    patch = patches.PathPatch(path, facecolor=color, lw=1)

    return patch
    

'''
Render the problem  
'''
def drawProblem(robotStart, robotGoal, polygons):
    fig, ax = setupPlot()
    patch = createPolygonPatch(robotStart, 'green')
    ax.add_patch(patch)    
    patch = createPolygonPatch(robotGoal, 'red')
    ax.add_patch(patch)    
    for p in range(0, len(polygons)):
        patch = createPolygonPatch(polygons[p], 'gray')
        ax.add_patch(patch)    
    plt.show()

'''
Grow a simple RRT 
'''

def growSimpleRRT(points):
    newPoints = {}
    adjListMap = {}

    # Root of the RRT
    root = (5.0, 5.0)
    newPoints[1] = root
    adjListMap[1] = []
    nextID = 2  # all new nodes get new IDs

    eps = 1e-9

    def dist2(a, b):
        return (a[0]-b[0])**2 + (a[1]-b[1])**2

    def closestPoint(p, a, b):
        ax, ay = a
        bx, by = b
        px, py = p

        ABx = bx - ax
        ABy = by - ay
        APx = px - ax
        APy = py - ay

        AB_len2 = ABx*ABx + ABy*ABy
        if AB_len2 == 0:
            return a, 0.0

        t = (APx*ABx + APy*ABy) / AB_len2
        t = max(0.0, min(1.0, t))
        proj = (ax + ABx*t, ay + ABy*t)
        return proj, t

    # iterate over sample points
    for pid in sorted(points.keys()):
        sample = points[pid]
        if dist2(sample, root) < eps:
            continue

        #find nearest point ON TREE
        bestDist = float("inf")
        bestLocation = None
        bestType = None            # "vertex" or "edge"
        bestVertexID = None
        bestEdge = None            # (u, v, t)

        # 1) check all vertices
        for vid, vcoord in newPoints.items():
            d2= dist2(sample, vcoord)
            if d2 < bestDist:
                bestDist = d2
                bestType = "vertex"
                bestVertexID = vid
                bestLocation = vcoord
                bestEdge = None

        # 2) check all edges
        for u in adjListMap:
            for v in adjListMap[u]:
                if u >= v:
                    continue  # avoid counting twice

                A = newPoints[u]
                B = newPoints[v]
                proj, t = closestPoint(sample, A, B)
                d2 = dist2(sample, proj)

                if d2 < bestDist:
                    if t < eps:
                        # projection is at A
                        bestDist = d2
                        bestType = "vertex"
                        bestVertexID = u
                        bestLocation = A
                        bestEdge = None
                    elif t > 1.0 - eps:
                        # projection is at B
                        bestDist = d2
                        bestType = "vertex"
                        bestVertexID = v
                        bestLocation = B
                        bestEdge = None
                    else:
                        # interior projection → split edge
                        bestDist = d2
                        bestType = "edge"
                        bestEdge = (u, v, t)
                        bestLocation = proj
                        bestVertexID = None

        if bestType == "edge":
            u, v, t = bestEdge

            splitID = nextID
            nextID += 1

            # insert split vertex
            newPoints[splitID] = bestLocation
            adjListMap[splitID] = []

            # remove old edge
            adjListMap[u] = [nbr for nbr in adjListMap[u] if nbr != v]
            adjListMap[v] = [nbr for nbr in adjListMap[v] if nbr != u]

            # add new edges
            adjListMap[u].append(splitID)
            adjListMap[splitID].append(u)

            adjListMap[v].append(splitID)
            adjListMap[splitID].append(v)

            parentID = splitID

        else:
            parentID = bestVertexID

        
        sampleID = nextID
        nextID += 1

        newPoints[sampleID] = sample
        adjListMap[sampleID] = [parentID]
        adjListMap[parentID].append(sampleID)

    return newPoints, adjListMap


'''
Perform basic search 
'''
def basicSearch(tree, start, goal):
    path = []
    
    # Your code goes here. As the result, the function should
    # return a list of vertex labels, e.g.
    #
    # path = [23, 15, 9, ..., 37]
    #
    # in which 23 would be the label for the start and 37 the
    # label for the goal.
    queue = [start]
    visited = set([start])
    parent = {}

    while queue:
        current = queue.pop(0)
        if current == goal:
            break
        for neighbor in tree.get(current, []):
            if neighbor not in visited:
                visited.add(neighbor)
                parent[neighbor]= current
                queue.append(neighbor)

    if goal not in visited:
        return path
    path.append(goal)
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    return path

'''
Display the RRT and Path
'''
def displayRRTandPath(points, tree, path, robotStart = None, robotGoal = None, polygons = None):
    
    # Your code goes here

    fig, ax = setupPlot()
    # You could start by copying code from the function
    # drawProblem and modify it to do what you need.
    if robotStart is not None and robotGoal is not None and polygons is not None:
        startP = createPolygonPatch(robotStart, 'green')
        ax.add_patch(startP)
    # You should draw the problem when applicable.
        goalP = createPolygonPatch(robotGoal, 'red')
        ax.add_patch(goalP)

    #draw obstacles
        for poly in polygons:
            polyPatch = createPolygonPatch(poly, 'gray')
            ax.add_patch(polyPatch)
    for pointa in tree:
        for pointb in tree[pointa]:
            x1, y1 = points[pointa]
            x2,y2 = points[pointb]
            ax.plot([x1/10.0, x2/10.0], [y1/10.0, y2/10.0], color = 'black', linewidth=0.7)
    for pid, (x, y) in points.items():
        ax.plot(x/10.0, y/10.0, 'ko', markersize=3)
    if path is not None and len(path) > 1:
        path_x = [points[node][0] / 10.0 for node in path]
        path_y = [points[node][1] / 10.0 for node in path]

        ax.plot(path_x, path_y, color='orange', linewidth=3) 
    plt.show()

'''
Collision checking
'''
def isCollisionFree(robot, point, obstacles):

    # Your code goes here.
    def translate(poly, dx, dy):
        return [(x + dx, y + dy) for (x, y) in poly]
    def project(poly, axis):
        min_p = float('inf')
        max_p = float('-inf')
        for (x, y) in poly:
            proj = x * axis[0] + y * axis[1]
            min_p = min(min_p, proj)
            max_p = max(max_p, proj)
        return min_p, max_p
    def polygonsIntersect(polyA, polyB):
        # test from both polygons
        for polygon in (polyA, polyB):
            for i in range(len(polygon)):
                x1, y1 = polygon[i]
                x2, y2= polygon[(i + 1) % len(polygon)]

                edgeX= x2 - x1
                edgeY = y2 - y1

                # normal axis (perpendicular)
                axis = (-edgeY, edgeX)

                minA, maxA = project(polyA, axis)
                minB, maxB = project(polyB, axis)

                #NO collision
                if maxA < minB or maxB < minA:
                    return False

        # No separate axis means polygons overlap
        return True
    rx, ry = point
    moved_robot = translate(robot, rx, ry)
    for (x, y) in moved_robot:
        if x < 0 or x > 10 or y < 0 or y > 10:
            return False   # outside workspace means collision
    for obs in obstacles:
        if polygonsIntersect(moved_robot, obs):
            return False   # actual collision

    return True   

'''
The full RRT algorithm
'''
def RRT(robot, obstacles, startPoint, goalPoint):

    points = {1: startPoint}
    tree = {1: []}
    path = []

    nextID = 2
    stepSize = 0.5
    maxSamples = 500
    goalThresh = 0.5

    def dist(a, b):
        return ((a[0]-b[0])**2 + (a[1]-b[1])**2)**0.5

    def nearestNode(pt):
        best = None
        bestD = float('inf')
        for vid, c in points.items():
            d = dist(pt, c)
            if d < bestD:
                bestD = d
                best = vid
        return best

    def steer(a, b):
        d = dist(a, b)
        if d <= stepSize:
            return b
        r = stepSize/d
        return (a[0] + r*(b[0]-a[0]), a[1] + r*(b[1]-a[1]))

    def edgeFree(q1, q2):
        steps = max(1, int(dist(q1, q2)/(stepSize/2.0)))
        for i in range(1, steps+1):
            t = i/steps
            x = q1[0] + t*(q2[0]-q1[0])
            y = q1[1] + t*(q2[1]-q1[1])
            if not isCollisionFree(robot, (x,y), obstacles):
                return False
        return True
    def makeRobotPoly(q):
        qx, qy = q
        return [(vx + qx, vy + qy) for (vx, vy) in robot]


    # Build RRT 
    for _ in range(maxSamples):

        # goal bias
        if np.random.rand() < 0.1:
            rnd = goalPoint
        else:
            rnd = (10*np.random.rand(), 10*np.random.rand())

        nearID = nearestNode(rnd)
        q_near = points[nearID]
        q_new = steer(q_near, rnd)

        if not isCollisionFree(robot, q_new, obstacles):
            continue
        if not edgeFree(q_near, q_new):
            continue

        newID = nextID
        nextID += 1
        points[newID] = q_new
        tree.setdefault(nearID, []).append(newID)
        tree[newID] = [nearID]

        # Check goal
        if dist(q_new, goalPoint) <= goalThresh:
            if isCollisionFree(robot, goalPoint, obstacles) and edgeFree(q_new, goalPoint):
                goalID = nextID
                nextID += 1
                points[goalID] = goalPoint
                tree[newID].append(goalID)
                tree[goalID] = [newID]
                path = basicSearch(tree, 1, goalID)

                robotStart = makeRobotPoly(startPoint)
                robotGoal  = makeRobotPoly(goalPoint)

                displayRRTandPath(points, tree, path, robotStart, robotGoal, obstacles)
                return points, tree, path
    robotStart = makeRobotPoly(startPoint)
    robotGoal  = makeRobotPoly(goalPoint)

    displayRRTandPath(points, tree, path, robotStart, robotGoal, obstacles)
    return points, tree, path

if __name__ == "__main__":
    
    # Retrive file name for input data
    if(len(sys.argv) < 6):
        print ("Five arguments required: python rrt.py [env-file] [x1] [y1] [x2] [y2]")
        exit()
    
    filename = sys.argv[1]
    x1 = float(sys.argv[2])
    y1 = float(sys.argv[3])
    x2 = float(sys.argv[4])
    y2 = float(sys.argv[5])

    # Read data and parse polygons
    lines = [line.rstrip('\n') for line in open(filename)]
    robot = []
    obstacles = []
    for line in range(0, len(lines)):
        xys = lines[line].split(';')
        polygon = []
        for p in range(0, len(xys)):
            xy = xys[p].split(',')
            polygon.append((float(xy[0]), float(xy[1])))
        if line == 0 :
            robot = polygon
        else:
            obstacles.append(polygon)

    # Print out the data
    print ("Robot:")
    print (str(robot))
    print ("Pologonal obstacles:")
    for p in range(0, len(obstacles)):
        print (str(obstacles[p]))
    print ("")

    # Visualize
    robotStart = []
    robotGoal = []

    for i in range(0, len(robot)):
        robotStart.append((robot[i][0] + x1, robot[i][1] + y1))
        robotGoal.append((robot[i][0] + x2, robot[i][1] + y2))
    drawProblem(robotStart, robotGoal, obstacles)

    # Example points for calling growSimpleRRT
    # You should expect many mroe points, e.g., 200-500
    points = dict()
    points[1] = (5, 5)
    points[2] = (7, 8.2)
    points[3] = (6.5, 5.2)
    points[4] = (0.3, 4)
    points[5] = (6, 3.7)
    points[6] = (9.7, 6.4)
    points[7] = (4.4, 2.8)
    points[8] = (9.1, 3.1)
    points[9] = (8.1, 6.5)
    points[10] = (0.7, 5.4)
    points[11] = (5.1, 3.9)
    points[12] = (2, 6)
    points[13] = (0.5, 6.7)
    points[14] = (8.3, 2.1)
    points[15] = (7.7, 6.3)
    points[16] = (7.9, 5)
    points[17] = (4.8, 6.1)
    points[18] = (3.2, 9.3)
    points[19] = (7.3, 5.8)
    points[20] = (9, 0.6)

    # Printing the points
    print ("")
    print ("The input points are:")
    print (str(points))
    print ("")
    
    points, adjListMap = growSimpleRRT(points)

    # Search for a solution  
    path = basicSearch(adjListMap, 1, 20)    

    # Your visualization code 
    displayRRTandPath(points, adjListMap, path) 

    # Solve a real RRT problem
    rrt_points, rrt_tree, rrt_path = RRT(robot, obstacles, (x1, y1), (x2, y2))

    
    # Your visualization code 
    #displayRRTandPath(points, adjListMap, path, robotStart, robotGoal, obstacles) 




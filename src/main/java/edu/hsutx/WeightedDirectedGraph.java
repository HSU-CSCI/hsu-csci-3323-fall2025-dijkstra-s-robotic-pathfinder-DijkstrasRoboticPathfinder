package edu.hsutx;

import java.util.List;
import java.util.ArrayDeque;

public class WeightedDirectedGraph {
    // Adjacency matrix for storing edge weights
    private static int vertexCount;
    private static double[][] adjacencyMatrixData;

    /***
     *
     * @param vertexQuantity: Total number of vertices, as an int.  We will start counting at vertex 1, not 0.
     * @param edgeList: an List of Edges containing start and end vertex # and weight.
     ***/
    public WeightedDirectedGraph(int vertexQuantity, List<Edge> edgeList) {
        vertexCount = Math.max(0, vertexQuantity);
        adjacencyMatrixData = new double[vertexCount + 1][vertexCount + 1];

        if (edgeList != null) {
            for (Edge edge : edgeList) {
                int start = edge.getStart();
                int end = edge.getEnd();
                double weight = edge.getWeight();
                // Only add valid edges
                if (start >= 1 && start <= vertexCount && end >= 1 && end <= vertexCount) {
                    adjacencyMatrixData[start][end] = weight;
                }
            }
        }

    }

    /***
     * returns true if vertex[start] has an edge to vertex[end], otherwise returns false
     * @param start
     * @param end
     */
    public static boolean isAdjacent(int start, int end) {
        if (!isValidVertex(start) || !isValidVertex(end)) {
            return false;
        }
        return adjacencyMatrixData[start][end] != 0.0;
    }

    /***
     * returns a 2d matrix of adjacency weights, with 0 values for non-adjacent vertices.
     * @return matrix of doubles representing adjacent edge weights
     */
    public static double[][] adjacencyMatrix() {
        return adjacencyMatrixData;
    }

    /***
     * Conducts a Breadth First Search and returns the path from start to end, or null if not connected.
     * For accurate testing reproduction, add new vertices to the queue from smallest to largest.
     * @param start
     * @param end
     * @return an array of integers containing the path of vertices to be traveled, including start and end.
     */
    public static int[] getBFSPath(int start, int end) {
        if (!isValidVertex(start) || !isValidVertex(end)) {
            return null;
        }

        boolean[] visited = new boolean[vertexCount + 1];
        int[] parent = new int[vertexCount + 1];
        for (int i = 0; i <= vertexCount; i++) {
            parent[i] = -1;
        }

        ArrayDeque<Integer> queue = new ArrayDeque<>();
        visited[start] = true;
        queue.add(start);

        boolean found = false;
        while (!queue.isEmpty()) {
            int current = queue.remove();
            if (current == end) {
                found = true;
                break;
            }
            // Go through neighbors in order
            for (int neighbor = 1; neighbor <= vertexCount; neighbor++) {
                if (adjacencyMatrixData[current][neighbor] != 0.0 && !visited[neighbor]) {
                    visited[neighbor] = true;
                    parent[neighbor] = current;
                    queue.add(neighbor);
                }
            }
        }

        if (!found) {
            return null;
        }

        return buildPath(start, end, parent);
    }

    /***
     * Conducts a Depth First Search, and returns the path from start to end, or null if not connected.
     * Again, for accurate testing reproduction, add new vertices to the stack from smallest to largest.
     * @param start
     * @param end
     * @return an array of integers containing the path of vertices to be traveled, including start and end.
     */
    public static int[] getDFSPath(int start, int end) {
        if (!isValidVertex(start) || !isValidVertex(end)) {
            return null;
        }

        boolean[] visited = new boolean[vertexCount + 1];
        int[] parent = new int[vertexCount + 1];
        for (int i = 0; i <= vertexCount; i++) parent[i] = -1;

        ArrayDeque<Integer> stack = new ArrayDeque<>();
        stack.push(start);
        parent[start] = -1;

        boolean found = false;
        while (!stack.isEmpty()) {
            int current = stack.pop();
            if (visited[current]) continue;
            visited[current] = true;
            if (current == end) { found = true; break; }

            // Add neighbors from smallest to largest (push in ascending order)
            for (int neighbor = 1; neighbor <= vertexCount; neighbor++) {
                if (adjacencyMatrixData[current][neighbor] != 0.0 && !visited[neighbor]) {
                    if (parent[neighbor] == -1) {
                        parent[neighbor] = current;
                    }
                    stack.push(neighbor);
                }
            }
        }

        if (!found) return null;
        return buildPath(start, end, parent);
    }

    /***
     * Returns a list of vertices in order of traversal for the shortest path generated using Dykstra's Algorithm
     * @param start
     * @param end
     * @return
     */
    public int[] getDijkstrasPath(int start, int end) {
        if (!isValidVertex(start) || !isValidVertex(end)) {
            return null;
        }

        double[] dist = new double[vertexCount + 1];
        int[] parent = new int[vertexCount + 1];
        boolean[] visited = new boolean[vertexCount + 1];

        for (int i = 1; i <= vertexCount; i++) {
            dist[i] = Double.POSITIVE_INFINITY;
            parent[i] = -1;
            visited[i] = false;
        }
        dist[start] = 0.0;

        for (int count = 1; count <= vertexCount; count++) {
            int u = -1;
            double minDist = Double.POSITIVE_INFINITY;
            for (int v = 1; v <= vertexCount; v++) {
                if (!visited[v] && dist[v] < minDist) {
                    minDist = dist[v];
                    u = v;
                }
            }

            if (u == -1 || minDist == Double.POSITIVE_INFINITY) {
                break; // remaining vertices are unreachable
            }
            visited[u] = true;
            if (u == end) {
                break; // reached destination
            }

            for (int v = 1; v <= vertexCount; v++) {
                double w = adjacencyMatrixData[u][v];
                if (!visited[v] && w != 0.0) {
                    double alt = dist[u] + w;
                    if (alt < dist[v]) {
                        dist[v] = alt;
                        parent[v] = u;
                    }
                }
            }
        }

        if (dist[end] == Double.POSITIVE_INFINITY) {
            return null; // no path
        }

        return buildPath(start, end, parent);
    }

    // Helpers
    // Checks if vertex is in valid range
    private static boolean isValidVertex(int v) {
        return v >= 1 && v <= vertexCount;
    }

    // (Recursive DFS helper removed; using iterative stack-based DFS)

    // Builds the path from parent array (used in BFS/DFS/Dijkstra)
    private static int[] buildPath(int start, int end, int[] parent) {
        int length = 0;
        for (int cur = end; cur != -1; cur = parent[cur]) {
            length++;
            if (cur == start) {
                break;
            }
        }

        int[] path = new int[length];
        int index = length - 1;
        for (int cur = end; cur != -1; cur = parent[cur]) {
            path[index--] = cur;
            if (cur == start) {
                break;
            }
        }
        return path;
    }


}


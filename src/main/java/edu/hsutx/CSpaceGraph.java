package edu.hsutx;

import java.util.ArrayList;

public class CSpaceGraph extends WeightedDirectedGraph {
    private int width;
    private int height;
    private int[][] coordToVertex; // -1 for blocked/unassigned; otherwise vertex id starting at 1
    private Point[] vertexToPoint; // 1-indexed mapping back to coordinates

    /***
     * Convert a cspace to weighted, directed graph
     * a cspace is a 2d matrix representing a robot's ability to navigate through a location in physical space.
     * cspace[x][y] represents location x,y, with coordinate 0,0 at the upper left.
     * The value is set to 1 if the space is blocked (the robot cannot safely pass) and 0 if it is not blocked
     * The graph should be created so that each empty (0) spot is converted to a vertex, with edges to each adjacent unblocked spot
     * For edges moving straight left, right, up, down, the weight of the edge should be set to 1.
     * For diagonal edges, the weight of the edge should be set to the square root of 2
     * You will want to add the x,y coordinates to your vertex data
     * @param cspace
     */
    public CSpaceGraph(int[][] cspace) {
        super(0, new ArrayList<Edge>()); 
        // Initialize graph with 0 vertices and empty edge list, will populate below

        if (cspace == null || cspace.length == 0) {
            this.width = 0;
            this.height = 0;
            this.coordToVertex = new int[0][0];
            this.vertexToPoint = new Point[1];
            return;
        }

        this.width = cspace.length;
        this.height = cspace[0].length;
        this.coordToVertex = new int[width][height];

        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                coordToVertex[x][y] = -1;
            }
        }

        // Assign vertex ids to all free cells (value 0)
        int vId = 0;
        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                if (cspace[x][y] == 0) {
                    vId++;
                    coordToVertex[x][y] = vId;
                }
            }
        }

        this.vertexToPoint = new Point[vId + 1];
        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                int id = coordToVertex[x][y];
                if (id > 0) {
                    vertexToPoint[id] = new Point(x, y);
                }
            }
        }
    }

    /***
     * Wrapper Class for getDykstraPath using points for cspaces
     * @param start
     * @param end
     * @return
     */
    public Point[] getDijkstrasPath(Point start, Point end) {
        if (start == null || end == null) return new Point[0];
        int sx = start.getX();
        int sy = start.getY();
        int ex = end.getX();
        int ey = end.getY();

        if (sx < 0 || sy < 0 || ex < 0 || ey < 0 || sx >= width || sy >= height || ex >= width || ey >= height) {
            return new Point[0];
        }

        // Simple grid-based Dijkstra using a priority queue
        double[][] dist = new double[width][height];
        int[][] px = new int[width][height];
        int[][] py = new int[width][height];
        boolean[][] visited = new boolean[width][height];

        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                dist[x][y] = Double.POSITIVE_INFINITY;
                px[x][y] = -1;
                py[x][y] = -1;
                visited[x][y] = false;
            }
        }

        java.util.PriorityQueue<int[]> pq = new java.util.PriorityQueue<>(
                (a, b) -> Double.compare(dist[a[0]][a[1]], dist[b[0]][b[1]])
        );

        if (coordToVertex[sx][sy] <= 0 || coordToVertex[ex][ey] <= 0) return new Point[0];

        dist[sx][sy] = 0.0;
        pq.add(new int[]{sx, sy});

        int[] dx = {-1,-1,-1,0,0,1,1,1};
        int[] dy = {-1,0,1,-1,1,-1,0,1};

        while (!pq.isEmpty()) {
            int[] cur = pq.poll();
            int x = cur[0], y = cur[1];
            if (visited[x][y]) continue;
            visited[x][y] = true;
            if (x == ex && y == ey) break;

            for (int i = 0; i < 8; i++) {
                int nx = x + dx[i];
                int ny = y + dy[i];
                if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
                if (coordToVertex[nx][ny] <= 0) continue; // blocked
                double w = (dx[i] == 0 || dy[i] == 0) ? 1.0 : Math.sqrt(2.0);
                double alt = dist[x][y] + w;
                if (alt < dist[nx][ny]) {
                    dist[nx][ny] = alt;
                    px[nx][ny] = x;
                    py[nx][ny] = y;
                    pq.add(new int[]{nx, ny});
                }
            }
        }

        if (Double.isInfinite(dist[ex][ey])) return new Point[0];

        // Reconstruct path
        java.util.ArrayList<Point> rev = new java.util.ArrayList<>();
        int cx = ex, cy = ey;
        while (cx != -1 && cy != -1) {
            rev.add(new Point(cx, cy));
            int tcx = px[cx][cy];
            int tcy = py[cx][cy];
            cx = tcx;
            cy = tcy;
        }
        // reverse to start->end order
        Point[] result = new Point[rev.size()];
        for (int i = 0; i < rev.size(); i++) {
            result[i] = rev.get(rev.size() - 1 - i);
        }
        return result;
    }
}

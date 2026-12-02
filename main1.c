
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

#define MAX_ROBOTS 10
#define MAX_TASKS 20
#define MAX_LOCATIONS 10
#define MAX_HUFFMAN_NODES 512
#define MAX_KNAPSACK_CAPACITY 1000
#define MAX_LCS_LENGTH 100
#define MAX_MATRICES 10
#define MAX_OBST_KEYS 10
#define MAX_QUEENS 10
#define MAX_SUBSET_ITEMS 20
#define INF 1000000000

/* =========================================================
   STEP 0: DATA STRUCTURES
   ========================================================= */

typedef struct {
    int id, location, capacity_kg, battery;
} Robot;

typedef struct {
    int id, start, end, weight_kg, priority, duration, assigned_robot;
} Task;

typedef struct {
    int vertices;
    int adj[MAX_LOCATIONS][MAX_LOCATIONS];
} Graph;

typedef struct {
    int id, start, finish;
} Activity;

typedef struct {
    int u, v, weight;
} MSTEdge;

void print_line(void)
{
    printf("----------------------------------------------------\n");
}

/* =========================================================
   STEP 1: DISPLAY ROBOTS, TASKS AND GRAPH
   ========================================================= */

void display_robots(Robot robots[], int n)
{
    int i;

    printf("\nWAREHOUSE ROBOTS\n");
    print_line();

    for (i = 0; i < n; i++)
        printf("Robot %d | Location %d | Capacity %d kg | Battery %d\n",
               robots[i].id, robots[i].location,
               robots[i].capacity_kg, robots[i].battery);
}

void display_tasks(Task tasks[], int n)
{
    int i;

    printf("\nWAREHOUSE TASKS\n");
    print_line();

    for (i = 0; i < n; i++)
        printf("Task %d | Start %d | End %d | Weight %d kg | Priority %d | Duration %d\n",
               tasks[i].id, tasks[i].start, tasks[i].end,
               tasks[i].weight_kg, tasks[i].priority, tasks[i].duration);
}

void display_graph(Graph *g)
{
    int i, j;

    printf("\nWAREHOUSE LOCATION GRAPH\n");
    print_line();

    for (i = 0; i < g->vertices; i++) {
        for (j = 0; j < g->vertices; j++) {
            if (g->adj[i][j] == INF)
                printf("%6s", "-");
            else
                printf("%6d", g->adj[i][j]);
        }
        printf("\n");
    }
}

/* =========================================================
   STEP 2.1: MERGE SORT BY PRIORITY
   ========================================================= */

void merge_tasks(Task tasks[], int left, int mid, int right)
{
    Task temp[MAX_TASKS];
    int i = left, j = mid + 1, k = 0;

    while (i <= mid && j <= right) {
        if (tasks[i].priority >= tasks[j].priority)
            temp[k++] = tasks[i++];
        else
            temp[k++] = tasks[j++];
    }

    while (i <= mid)
        temp[k++] = tasks[i++];

    while (j <= right)
        temp[k++] = tasks[j++];

    for (i = 0; i < k; i++)
        tasks[left + i] = temp[i];
}

void merge_sort_tasks(Task tasks[], int left, int right)
{
    if (left < right) {
        int mid = left + (right - left) / 2;

        merge_sort_tasks(tasks, left, mid);
        merge_sort_tasks(tasks, mid + 1, right);
        merge_tasks(tasks, left, mid, right);
    }
}

/* =========================================================
   STEP 2.2: QUICK SORT BY TASK ID
   ========================================================= */

int partition_tasks(Task tasks[], int low, int high)
{
    int pivot = tasks[high].id;
    int i = low - 1, j;
    Task temp;

    for (j = low; j < high; j++) {
        if (tasks[j].id <= pivot) {
            i++;
            temp = tasks[i];
            tasks[i] = tasks[j];
            tasks[j] = temp;
        }
    }

    temp = tasks[i + 1];
    tasks[i + 1] = tasks[high];
    tasks[high] = temp;

    return i + 1;
}

void quick_sort_tasks(Task tasks[], int low, int high)
{
    if (low < high) {
        int p = partition_tasks(tasks, low, high);
        quick_sort_tasks(tasks, low, p - 1);
        quick_sort_tasks(tasks, p + 1, high);
    }
}

/* =========================================================
   STEP 2.3: BINARY SEARCH
   ========================================================= */

int binary_search_task(Task tasks[], int n, int target)
{
    int low = 0, high = n - 1;

    while (low <= high) {
        int mid = low + (high - low) / 2;

        if (tasks[mid].id == target)
            return mid;
        if (tasks[mid].id < target)
            low = mid + 1;
        else
            high = mid - 1;
    }

    return -1;
}

/* =========================================================
   STEP 2.4: KADANE'S MAXIMUM SUBARRAY
   ========================================================= */

int kadane_max_subarray(int arr[], int n)
{
    int current, best, i;

    if (n <= 0)
        return 0;

    current = best = arr[0];

    for (i = 1; i < n; i++) {
        current = (current < 0) ? arr[i] : current + arr[i];

        if (current > best)
            best = current;
    }

    return best;
}

/* =========================================================
   STEP 3: GREEDY ROBOT TASK ALLOCATION
   ========================================================= */

void greedy_task_allocation(Robot robots[], int nr,
                            Task tasks[], int nt)
{
    int i, j, allocated = 0;

    printf("\nSTEP 3: GREEDY TASK ALLOCATION\n");
    print_line();

    for (i = 0; i < nt; i++)
        tasks[i].assigned_robot = -1;

    for (i = 0; i < nt; i++) {
        int best = -1;

        for (j = 0; j < nr; j++) {
            if (robots[j].capacity_kg >= tasks[i].weight_kg &&
                robots[j].battery >= tasks[i].duration) {
                if (best == -1 ||
                    robots[j].battery > robots[best].battery)
                    best = j;
            }
        }

        if (best >= 0) {
            tasks[i].assigned_robot = robots[best].id;
            robots[best].battery -= tasks[i].duration;
            allocated++;
            printf("Task %d assigned to Robot %d\n",
                   tasks[i].id, robots[best].id);
        } else {
            printf("Task %d could not be assigned\n", tasks[i].id);
        }
    }

    printf("Allocated tasks: %d/%d\n", allocated, nt);
}

/* =========================================================
   STEP 5.1: DIJKSTRA
   ========================================================= */

void dijkstra(Graph *g, int source)
{
    int dist[MAX_LOCATIONS], visited[MAX_LOCATIONS] = {0};
    int i, j, u;

    if (source < 0 || source >= g->vertices)
        return;

    for (i = 0; i < g->vertices; i++)
        dist[i] = INF;

    dist[source] = 0;

    for (i = 0; i < g->vertices; i++) {
        int minimum = INF;
        u = -1;

        for (j = 0; j < g->vertices; j++) {
            if (!visited[j] && dist[j] < minimum) {
                minimum = dist[j];
                u = j;
            }
        }

        if (u == -1)
            break;

        visited[u] = 1;

        for (j = 0; j < g->vertices; j++) {
            int w = g->adj[u][j];

            if (!visited[j] && w != INF && w >= 0 &&
                dist[u] != INF && dist[u] <= INF - w &&
                dist[u] + w < dist[j])
                dist[j] = dist[u] + w;
        }
    }

    printf("\nSTEP 5.1: DIJKSTRA SHORTEST PATHS\n");
    print_line();

    for (i = 0; i < g->vertices; i++) {
        if (dist[i] == INF)
            printf("To %d: Unreachable\n", i);
        else
            printf("To %d: Cost %d\n", i, dist[i]);
    }
}

/* =========================================================
   STEP 5.2: BELLMAN-FORD
   ========================================================= */

void bellman_ford(Graph *g, int source)
{
    int dist[MAX_LOCATIONS];
    int i, u, v, changed;

    if (source < 0 || source >= g->vertices)
        return;

    for (i = 0; i < g->vertices; i++)
        dist[i] = INF;

    dist[source] = 0;

    for (i = 0; i < g->vertices - 1; i++) {
        changed = 0;

        for (u = 0; u < g->vertices; u++) {
            for (v = 0; v < g->vertices; v++) {
                int w = g->adj[u][v];

                if (u != v && w != INF && dist[u] != INF &&
                    (long long)dist[u] + w < dist[v]) {
                    dist[v] = dist[u] + w;
                    changed = 1;
                }
            }
        }

        if (!changed)
            break;
    }

    for (u = 0; u < g->vertices; u++) {
        for (v = 0; v < g->vertices; v++) {
            int w = g->adj[u][v];

            if (u != v && w != INF && dist[u] != INF &&
                (long long)dist[u] + w < dist[v]) {
                printf("\nNegative-weight cycle detected.\n");
                return;
            }
        }
    }

    printf("\nSTEP 5.2: BELLMAN-FORD\n");
    print_line();

    for (i = 0; i < g->vertices; i++) {
        if (dist[i] == INF)
            printf("To %d: Unreachable\n", i);
        else
            printf("To %d: Cost %d\n", i, dist[i]);
    }
}

/* =========================================================
   STEP 5.3: FLOYD-WARSHALL
   ========================================================= */

void floyd_warshall(Graph *g)
{
    int dist[MAX_LOCATIONS][MAX_LOCATIONS];
    int i, j, k;

    for (i = 0; i < g->vertices; i++)
        for (j = 0; j < g->vertices; j++)
            dist[i][j] = (i == j) ? 0 : g->adj[i][j];

    for (k = 0; k < g->vertices; k++)
        for (i = 0; i < g->vertices; i++)
            for (j = 0; j < g->vertices; j++)
                if (dist[i][k] != INF && dist[k][j] != INF &&
                    (long long)dist[i][k] + dist[k][j] < dist[i][j])
                    dist[i][j] = dist[i][k] + dist[k][j];

    printf("\nSTEP 5.3: FLOYD-WARSHALL\n");
    print_line();

    for (i = 0; i < g->vertices; i++) {
        for (j = 0; j < g->vertices; j++) {
            if (dist[i][j] == INF)
                printf("%6s", "-");
            else
                printf("%6d", dist[i][j]);
        }
        printf("\n");
    }
}

/* =========================================================
   STEP 5.4: PRIM'S MINIMUM SPANNING TREE
   ========================================================= */

void prim_mst(Graph *g)
{
    int key[MAX_LOCATIONS], parent[MAX_LOCATIONS];
    int used[MAX_LOCATIONS] = {0};
    int i, j, u, total = 0;

    for (i = 0; i < g->vertices; i++) {
        key[i] = INF;
        parent[i] = -1;
    }

    key[0] = 0;

    for (i = 0; i < g->vertices; i++) {
        int minimum = INF;
        u = -1;

        for (j = 0; j < g->vertices; j++)
            if (!used[j] && key[j] < minimum) {
                minimum = key[j];
                u = j;
            }

        if (u == -1) {
            printf("\nPrim: graph is disconnected.\n");
            return;
        }

        used[u] = 1;

        for (j = 0; j < g->vertices; j++)
            if (!used[j] && g->adj[u][j] != INF &&
                g->adj[u][j] < key[j]) {
                key[j] = g->adj[u][j];
                parent[j] = u;
            }
    }

    printf("\nSTEP 5.4: PRIM MST\n");
    print_line();

    for (i = 1; i < g->vertices; i++) {
        printf("%d -- %d : %d\n",
               parent[i], i, g->adj[parent[i]][i]);
        total += g->adj[parent[i]][i];
    }

    printf("Total MST cost: %d\n", total);
}

/* =========================================================
   STEP 5.5: KRUSKAL'S MINIMUM SPANNING TREE
   ========================================================= */

int find_parent(int parent[], int x)
{
    if (parent[x] != x)
        parent[x] = find_parent(parent, parent[x]);

    return parent[x];
}

void union_sets(int parent[], int rank[], int x, int y)
{
    int rx = find_parent(parent, x);
    int ry = find_parent(parent, y);

    if (rx == ry)
        return;

    if (rank[rx] < rank[ry])
        parent[rx] = ry;
    else if (rank[rx] > rank[ry])
        parent[ry] = rx;
    else {
        parent[ry] = rx;
        rank[rx]++;
    }
}

void kruskal_mst(Graph *g)
{
    MSTEdge edges[MAX_LOCATIONS * MAX_LOCATIONS];
    int parent[MAX_LOCATIONS], rank[MAX_LOCATIONS] = {0};
    int count = 0, selected = 0, total = 0;
    int i, j, k;

    for (i = 0; i < g->vertices; i++)
        for (j = i + 1; j < g->vertices; j++)
            if (g->adj[i][j] != INF) {
                edges[count].u = i;
                edges[count].v = j;
                edges[count].weight = g->adj[i][j];
                count++;
            }

    for (i = 0; i < count - 1; i++)
        for (j = 0; j < count - i - 1; j++)
            if (edges[j].weight > edges[j + 1].weight) {
                MSTEdge temp = edges[j];
                edges[j] = edges[j + 1];
                edges[j + 1] = temp;
            }

    for (i = 0; i < g->vertices; i++)
        parent[i] = i;

    printf("\nSTEP 5.5: KRUSKAL MST\n");
    print_line();

    for (k = 0; k < count && selected < g->vertices - 1; k++) {
        int u = edges[k].u;
        int v = edges[k].v;

        if (find_parent(parent, u) != find_parent(parent, v)) {
            printf("%d -- %d : %d\n", u, v, edges[k].weight);
            union_sets(parent, rank, u, v);
            total += edges[k].weight;
            selected++;
        }
    }

    if (selected != g->vertices - 1)
        printf("Graph is disconnected; no spanning tree exists.\n");
    else
        printf("Total MST cost: %d\n", total);
}

/* =========================================================
   STEP 6.1: ACTIVITY SELECTION
   ========================================================= */

void activity_selection(Activity activities[], int n)
{
    int i, j, count = 0;
    Activity temp;

    for (i = 0; i < n - 1; i++)
        for (j = 0; j < n - i - 1; j++)
            if (activities[j].finish > activities[j + 1].finish) {
                temp = activities[j];
                activities[j] = activities[j + 1];
                activities[j + 1] = temp;
            }

    printf("\nSTEP 6.1: ACTIVITY SELECTION\n");
    print_line();

    if (n <= 0)
        return;

    printf("Activity %d: [%d, %d]\n",
           activities[0].id, activities[0].start,
           activities[0].finish);

    count = 1;
    j = 0;

    for (i = 1; i < n; i++)
        if (activities[i].start >= activities[j].finish) {
            printf("Activity %d: [%d, %d]\n",
                   activities[i].id, activities[i].start,
                   activities[i].finish);
            j = i;
            count++;
        }

    printf("Selected activities: %d\n", count);
}

/* =========================================================
   STEP 6.2: INTERVAL PARTITIONING
   ========================================================= */

void interval_partitioning(Activity activities[], int n)
{
    Activity sorted[MAX_TASKS], temp;
    int roomEnd[MAX_TASKS];
    int roomCount = 0, i, j;

    if (n < 0 || n > MAX_TASKS)
        return;

    memcpy(sorted, activities, (size_t)n * sizeof(Activity));

    for (i = 0; i < n - 1; i++)
        for (j = 0; j < n - i - 1; j++)
            if (sorted[j].start > sorted[j + 1].start) {
                temp = sorted[j];
                sorted[j] = sorted[j + 1];
                sorted[j + 1] = temp;
            }

    printf("\nSTEP 6.2: INTERVAL PARTITIONING\n");
    print_line();

    for (i = 0; i < n; i++) {
        int room = -1;

        for (j = 0; j < roomCount; j++)
            if (roomEnd[j] <= sorted[i].start) {
                room = j;
                break;
            }

        if (room == -1)
            room = roomCount++;

        roomEnd[room] = sorted[i].finish;

        printf("Activity %d assigned to room %d\n",
               sorted[i].id, room + 1);
    }

    printf("Rooms required: %d\n", roomCount);
}

/* =========================================================
   STEP 6.3: HUFFMAN CODING
   ========================================================= */

typedef struct HuffmanNode {
    char ch;
    int freq;
    struct HuffmanNode *left, *right;
} HuffmanNode;

HuffmanNode *new_huffman_node(char ch, int freq)
{
    HuffmanNode *node = malloc(sizeof(HuffmanNode));

    if (!node) {
        fprintf(stderr, "Memory allocation failed.\n");
        exit(EXIT_FAILURE);
    }

    node->ch = ch;
    node->freq = freq;
    node->left = NULL;
    node->right = NULL;

    return node;
}

void sort_huffman_nodes(HuffmanNode *nodes[], int n)
{
    int i, j;

    for (i = 0; i < n - 1; i++)
        for (j = 0; j < n - i - 1; j++)
            if (nodes[j]->freq > nodes[j + 1]->freq) {
                HuffmanNode *temp = nodes[j];
                nodes[j] = nodes[j + 1];
                nodes[j + 1] = temp;
            }
}

void print_huffman_codes(HuffmanNode *root, char code[], int depth)
{
    if (!root)
        return;

    if (!root->left && !root->right) {
        code[depth] = '\0';
        printf("%c : %s\n", root->ch, depth ? code : "0");
        return;
    }

    code[depth] = '0';
    print_huffman_codes(root->left, code, depth + 1);

    code[depth] = '1';
    print_huffman_codes(root->right, code, depth + 1);
}

void free_huffman_tree(HuffmanNode *root)
{
    if (!root)
        return;

    free_huffman_tree(root->left);
    free_huffman_tree(root->right);
    free(root);
}

void huffman_coding(char chars[], int freq[], int n)
{
    HuffmanNode *nodes[MAX_HUFFMAN_NODES];
    char code[MAX_HUFFMAN_NODES];
    int count = n, i;

    if (n <= 0 || n > MAX_HUFFMAN_NODES / 2) {
        printf("Invalid Huffman input size.\n");
        return;
    }

    for (i = 0; i < n; i++) {
        if (freq[i] < 0) {
            printf("Frequencies cannot be negative.\n");
            return;
        }

        nodes[i] = new_huffman_node(chars[i], freq[i]);
    }

    while (count > 1) {
        HuffmanNode *left, *right, *parent;

        sort_huffman_nodes(nodes, count);
        left = nodes[0];
        right = nodes[1];

        if (left->freq > INT_MAX - right->freq) {
            printf("Huffman frequency overflow.\n");
            free_huffman_tree(left);
            free_huffman_tree(right);
            for (i = 2; i < count; i++)
                free_huffman_tree(nodes[i]);
            return;
        }

        parent = new_huffman_node('$', left->freq + right->freq);
        parent->left = left;
        parent->right = right;
        nodes[0] = parent;
        nodes[1] = nodes[count - 1];
        count--;
    }

    printf("\nSTEP 6.3: HUFFMAN CODING\n");
    print_line();
    print_huffman_codes(nodes[0], code, 0);
    free_huffman_tree(nodes[0]);
}

/* =========================================================
   STEP 7.1: 0/1 KNAPSACK
   ========================================================= */

int knapsack_01(int weights[], int values[], int n, int capacity)
{
    int dp[MAX_TASKS + 1][MAX_KNAPSACK_CAPACITY + 1];
    int i, w;

    if (n < 0 || n > MAX_TASKS ||
        capacity < 0 || capacity > MAX_KNAPSACK_CAPACITY)
        return -1;

    for (i = 0; i <= n; i++) {
        for (w = 0; w <= capacity; w++) {
            if (i == 0 || w == 0)
                dp[i][w] = 0;
            else if (weights[i - 1] >= 0 &&
                     weights[i - 1] <= w) {
                int include =
                    values[i - 1] + dp[i - 1][w - weights[i - 1]];

                dp[i][w] = include > dp[i - 1][w]
                    ? include : dp[i - 1][w];
            } else {
                dp[i][w] = dp[i - 1][w];
            }
        }
    }

    return dp[n][capacity];
}

/* =========================================================
   STEP 7.2: LONGEST COMMON SUBSEQUENCE
   ========================================================= */

int lcs_length(const char *a, const char *b)
{
    int dp[MAX_LCS_LENGTH + 1][MAX_LCS_LENGTH + 1];
    int m = (int)strlen(a), n = (int)strlen(b);
    int i, j;

    if (m > MAX_LCS_LENGTH || n > MAX_LCS_LENGTH)
        return -1;

    for (i = 0; i <= m; i++)
        dp[i][0] = 0;

    for (j = 0; j <= n; j++)
        dp[0][j] = 0;

    for (i = 1; i <= m; i++)
        for (j = 1; j <= n; j++)
            if (a[i - 1] == b[j - 1])
                dp[i][j] = dp[i - 1][j - 1] + 1;
            else
                dp[i][j] = dp[i - 1][j] > dp[i][j - 1]
                    ? dp[i - 1][j] : dp[i][j - 1];

    return dp[m][n];
}

/* =========================================================
   STEP 7.3: MATRIX CHAIN MULTIPLICATION
   ========================================================= */

long long matrix_chain_multiplication(int dims[], int n)
{
    long long dp[MAX_MATRICES][MAX_MATRICES];
    int i, j, k, length;

    if (n <= 0 || n >= MAX_MATRICES)
        return -1;

    for (i = 1; i <= n; i++)
        dp[i][i] = 0;

    for (length = 2; length <= n; length++)
        for (i = 1; i <= n - length + 1; i++) {
            j = i + length - 1;
            dp[i][j] = LLONG_MAX;

            for (k = i; k < j; k++) {
                long long cost =
                    dp[i][k] + dp[k + 1][j] +
                    (long long)dims[i - 1] * dims[k] * dims[j];

                if (cost < dp[i][j])
                    dp[i][j] = cost;
            }
        }

    return dp[1][n];
}

/* =========================================================
   STEP 7.4: OPTIMAL BINARY SEARCH TREE
   ========================================================= */

long long optimal_bst(int keys[], int freq[], int n)
{
    long long cost[MAX_OBST_KEYS][MAX_OBST_KEYS];
    int i, j, r, length;

    if (n <= 0 || n > MAX_OBST_KEYS)
        return -1;

    for (i = 0; i < n; i++)
        cost[i][i] = freq[i];

    for (length = 2; length <= n; length++) {
        for (i = 0; i <= n - length; i++) {
            long long sum = 0;
            j = i + length - 1;
            cost[i][j] = LLONG_MAX;

            for (r = i; r <= j; r++)
                sum += freq[r];

            for (r = i; r <= j; r++) {
                long long left = (r > i) ? cost[i][r - 1] : 0;
                long long right = (r < j) ? cost[r + 1][j] : 0;
                long long value = left + right + sum;

                if (value < cost[i][j])
                    cost[i][j] = value;
            }
        }
    }

    (void)keys;
    printf("Optimal BST minimum search cost: %lld\n", cost[0][n - 1]);
    return cost[0][n - 1];
}

/* =========================================================
   STEP 8.1: N-QUEENS USING BACKTRACKING
   ========================================================= */

int queen_position[MAX_QUEENS];
long long queen_solutions;

int is_safe_queen(int row, int col)
{
    int i;

    for (i = 0; i < row; i++)
        if (queen_position[i] == col ||
            abs(queen_position[i] - col) == abs(i - row))
            return 0;

    return 1;
}

void solve_n_queens(int row, int n)
{
    int col, i;

    if (row == n) {
        queen_solutions++;

        if (queen_solutions == 1) {
            printf("One solution (row -> column):\n");
            for (i = 0; i < n; i++)
                printf("%d -> %d\n", i + 1, queen_position[i] + 1);
        }
        return;
    }

    for (col = 0; col < n; col++) {
        if (is_safe_queen(row, col)) {
            queen_position[row] = col;
            solve_n_queens(row + 1, n);
        }
    }
}

void n_queens(int n)
{
    queen_solutions = 0;

    printf("\nSTEP 8.1: N-QUEENS\n");
    print_line();

    if (n < 1 || n > MAX_QUEENS) {
        printf("Board size must be 1 to %d.\n", MAX_QUEENS);
        return;
    }

    solve_n_queens(0, n);

    if (queen_solutions == 0)
        printf("No solutions.\n");
    else
        printf("Total solutions: %lld\n", queen_solutions);
}

/* =========================================================
   STEP 8.2: SUBSET SUM USING BACKTRACKING
   ========================================================= */

int subset_values[MAX_SUBSET_ITEMS];
int subset_solution[MAX_SUBSET_ITEMS];
int subset_n, subset_solutions;
long long subset_target;

void subset_sum_backtrack(int index, long long current_sum)
{
    int i, first;

    if (current_sum == subset_target) {
        subset_solutions++;
        printf("Solution %d: {", subset_solutions);
        first = 1;

        for (i = 0; i < index; i++)
            if (subset_solution[i]) {
                if (!first)
                    printf(", ");
                printf("%d", subset_values[i]);
                first = 0;
            }

        printf("}\n");
        return;
    }

    if (index >= subset_n)
        return;

    subset_solution[index] = 1;
    subset_sum_backtrack(index + 1,
                         current_sum + subset_values[index]);

    subset_solution[index] = 0;
    subset_sum_backtrack(index + 1, current_sum);
}

void subset_sum(int values[], int n, long long target)
{
    int i;

    printf("\nSTEP 8.2: SUBSET SUM\n");
    print_line();

    if (n < 0 || n > MAX_SUBSET_ITEMS) {
        printf("Invalid number of elements.\n");
        return;
    }

    for (i = 0; i < n; i++)
        if (values[i] < 0) {
            printf("This implementation requires nonnegative values.\n");
            return;
        }

    memcpy(subset_values, values, (size_t)n * sizeof(int));
    subset_n = n;
    subset_target = target;
    subset_solutions = 0;

    for (i = 0; i < n; i++)
        subset_solution[i] = 0;

    printf("Target: %lld\n", target);
    subset_sum_backtrack(0, 0);

    if (subset_solutions == 0)
        printf("No matching subset found.\n");
    else
        printf("Total solutions: %d\n", subset_solutions);
}

/* =========================================================
   STEP 8.3: TSP USING BRANCH-AND-BOUND
   ========================================================= */

typedef struct {
    int n;
    int cost[MAX_LOCATIONS][MAX_LOCATIONS];
    int visited[MAX_LOCATIONS];
    int path[MAX_LOCATIONS];
    int best_path[MAX_LOCATIONS];
    long long best_cost;
} TSPData;

long long tsp_min_outgoing(TSPData *tsp, int vertex)
{
    long long minimum = LLONG_MAX;
    int j;

    for (j = 0; j < tsp->n; j++)
        if (j != vertex && tsp->cost[vertex][j] < minimum)
            minimum = tsp->cost[vertex][j];

    return minimum;
}

long long tsp_lower_bound(TSPData *tsp, int current,
                          long long current_cost)
{
    long long bound = current_cost;
    int i;

    bound += tsp_min_outgoing(tsp, current);

    for (i = 0; i < tsp->n; i++)
        if (!tsp->visited[i])
            bound += tsp_min_outgoing(tsp, i);

    return bound;
}

void tsp_branch_and_bound(TSPData *tsp, int current,
                          int level, long long current_cost)
{
    int next, i;

    if (level == tsp->n) {
        long long total = current_cost + tsp->cost[current][0];

        if (total < tsp->best_cost) {
            tsp->best_cost = total;
            for (i = 0; i < tsp->n; i++)
                tsp->best_path[i] = tsp->path[i];
        }
        return;
    }

    for (next = 1; next < tsp->n; next++) {
        if (!tsp->visited[next]) {
            long long new_cost = current_cost + tsp->cost[current][next];

            tsp->visited[next] = 1;
            tsp->path[level] = next;

            if (new_cost < tsp->best_cost &&
                tsp_lower_bound(tsp, next, new_cost) < tsp->best_cost)
                tsp_branch_and_bound(tsp, next, level + 1, new_cost);

            tsp->visited[next] = 0;
        }
    }
}

void tsp_solve(int cost[MAX_LOCATIONS][MAX_LOCATIONS], int n)
{
    TSPData tsp;
    int i, j;

    printf("\nSTEP 8.3: TRAVELLING SALESMAN PROBLEM\n");
    print_line();

    if (n < 2 || n > MAX_LOCATIONS) {
        printf("TSP requires 2 to %d locations.\n", MAX_LOCATIONS);
        return;
    }

    tsp.n = n;
    tsp.best_cost = LLONG_MAX;

    for (i = 0; i < n; i++) {
        tsp.visited[i] = 0;
        tsp.path[i] = -1;
        tsp.best_path[i] = -1;

        for (j = 0; j < n; j++) {
            if (cost[i][j] < 0) {
                printf("TSP requires nonnegative costs.\n");
                return;
            }
            tsp.cost[i][j] = cost[i][j];
        }
    }

    tsp.visited[0] = 1;
    tsp.path[0] = 0;
    tsp_branch_and_bound(&tsp, 0, 1, 0);

    if (tsp.best_cost == LLONG_MAX) {
        printf("No complete tour exists.\n");
        return;
    }

    printf("Optimal tour: ");

    for (i = 0; i < n; i++)
        printf("%d -> ", tsp.best_path[i]);

    printf("0\nMinimum cost: %lld\n", tsp.best_cost);
}

/* =========================================================
   STEP 9.1: A* SEARCH
   ========================================================= */

void a_star(Graph *g, int start, int goal, int heuristic[])
{
    int g_score[MAX_LOCATIONS], f_score[MAX_LOCATIONS];
    int parent[MAX_LOCATIONS], closed[MAX_LOCATIONS] = {0};
    int i, j, current;

    printf("\nSTEP 9.1: A* SEARCH\n");
    print_line();

    if (start < 0 || start >= g->vertices ||
        goal < 0 || goal >= g->vertices) {
        printf("Invalid start or goal.\n");
        return;
    }

    for (i = 0; i < g->vertices; i++) {
        g_score[i] = INF;
        f_score[i] = INF;
        parent[i] = -1;
    }

    g_score[start] = 0;
    f_score[start] = heuristic[start];

    while (1) {
        int best = INF;
        current = -1;

        for (i = 0; i < g->vertices; i++)
            if (!closed[i] && f_score[i] < best) {
                best = f_score[i];
                current = i;
            }

        if (current == -1 || current == goal)
            break;

        closed[current] = 1;

        for (j = 0; j < g->vertices; j++) {
            int w = g->adj[current][j];

            if (j != current && w != INF && w >= 0 && !closed[j]) {
                long long tentative = (long long)g_score[current] + w;

                if (tentative < g_score[j] && tentative < INF) {
                    g_score[j] = (int)tentative;

                    if ((long long)g_score[j] + heuristic[j] < INF)
                        f_score[j] = g_score[j] + heuristic[j];
                    else
                        f_score[j] = INF;

                    parent[j] = current;
                }
            }
        }
    }

    if (current != goal || g_score[goal] == INF) {
        printf("No path found from %d to %d.\n", start, goal);
        return;
    }

    {
        int path[MAX_LOCATIONS], count = 0, node = goal;

        while (node != -1 && count < MAX_LOCATIONS) {
            path[count++] = node;
            node = parent[node];
        }

        printf("Path: ");

        for (i = count - 1; i >= 0; i--) {
            printf("%d", path[i]);
            if (i > 0)
                printf(" -> ");
        }

        printf("\nTotal path cost: %d\n", g_score[goal]);
    }
}

/* =========================================================
   STEP 9.2: FORD-FULKERSON MAXIMUM FLOW
   ========================================================= */

#define MAX_FLOW_VERTICES 10

int bfs_augmenting_path(
    int residual[MAX_FLOW_VERTICES][MAX_FLOW_VERTICES],
    int n, int source, int sink, int parent[])
{
    int queue[MAX_FLOW_VERTICES];
    int visited[MAX_FLOW_VERTICES] = {0};
    int front = 0, rear = 0;
    int u, v;

    queue[rear++] = source;
    visited[source] = 1;
    parent[source] = -1;

    while (front < rear) {
        u = queue[front++];

        for (v = 0; v < n; v++) {
            if (!visited[v] && residual[u][v] > 0) {
                queue[rear++] = v;
                parent[v] = u;
                visited[v] = 1;

                if (v == sink)
                    return 1;
            }
        }
    }

    return 0;
}

int ford_fulkerson(
    int capacity[MAX_FLOW_VERTICES][MAX_FLOW_VERTICES],
    int n, int source, int sink)
{
    int residual[MAX_FLOW_VERTICES][MAX_FLOW_VERTICES];
    int parent[MAX_FLOW_VERTICES];
    int max_flow = 0;
    int i, v, u;

    if (n < 2 || n > MAX_FLOW_VERTICES ||
        source < 0 || source >= n ||
        sink < 0 || sink >= n || source == sink) {
        printf("Invalid maximum-flow input.\n");
        return -1;
    }

    for (i = 0; i < n; i++)
        for (v = 0; v < n; v++) {
            if (capacity[i][v] < 0) {
                printf("Capacities cannot be negative.\n");
                return -1;
            }
            residual[i][v] = capacity[i][v];
        }

    while (bfs_augmenting_path(residual, n, source, sink, parent)) {
        int path_flow = INT_MAX;

        for (v = sink; v != source; v = parent[v]) {
            u = parent[v];

            if (residual[u][v] < path_flow)
                path_flow = residual[u][v];
        }

        for (v = sink; v != source; v = parent[v]) {
            u = parent[v];
            residual[u][v] -= path_flow;
            residual[v][u] += path_flow;
        }

        if (max_flow > INT_MAX - path_flow) {
            printf("Maximum flow exceeds integer range.\n");
            return -1;
        }

        max_flow += path_flow;
    }

    return max_flow;
}

/* =========================================================
   STEP 9.3: TOPOLOGICAL SORTING USING KAHN'S ALGORITHM
   ========================================================= */

void topological_sort(int adj[MAX_LOCATIONS][MAX_LOCATIONS], int n)
{
    int indegree[MAX_LOCATIONS] = {0};
    int queue[MAX_LOCATIONS], order[MAX_LOCATIONS];
    int front = 0, rear = 0, count = 0;
    int i, j;

    printf("\nSTEP 9.3: TOPOLOGICAL SORTING\n");
    print_line();

    if (n < 1 || n > MAX_LOCATIONS) {
        printf("Invalid graph size.\n");
        return;
    }

    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            if (adj[i][j] != 0)
                indegree[j]++;

    for (i = 0; i < n; i++)
        if (indegree[i] == 0)
            queue[rear++] = i;

    while (front < rear) {
        int u = queue[front++];
        order[count++] = u;

        for (j = 0; j < n; j++) {
            if (adj[u][j] != 0) {
                indegree[j]--;

                if (indegree[j] == 0)
                    queue[rear++] = j;
            }
        }
    }

    if (count != n) {
        printf("Graph contains a directed cycle; no topological order exists.\n");
        return;
    }

    printf("Task order: ");

    for (i = 0; i < count; i++) {
        printf("%d", order[i]);

        if (i < count - 1)
            printf(" -> ");
    }

    printf("\n");
}

/* =========================================================
   STEP 9.4: KOSARAJU'S STRONGLY CONNECTED COMPONENTS
   ========================================================= */

void kosaraju_dfs1(int adj[MAX_LOCATIONS][MAX_LOCATIONS],
                   int n, int vertex, int visited[],
                   int stack[], int *top)
{
    int i;

    visited[vertex] = 1;

    for (i = 0; i < n; i++)
        if (adj[vertex][i] && !visited[i])
            kosaraju_dfs1(adj, n, i, visited, stack, top);

    stack[++(*top)] = vertex;
}

void kosaraju_dfs2(int transpose[MAX_LOCATIONS][MAX_LOCATIONS],
                   int n, int vertex, int visited[])
{
    int i;

    visited[vertex] = 1;
    printf("%d ", vertex);

    for (i = 0; i < n; i++)
        if (transpose[vertex][i] && !visited[i])
            kosaraju_dfs2(transpose, n, i, visited);
}

void kosaraju_scc(int adj[MAX_LOCATIONS][MAX_LOCATIONS], int n)
{
    int transpose[MAX_LOCATIONS][MAX_LOCATIONS];
    int visited[MAX_LOCATIONS] = {0};
    int stack[MAX_LOCATIONS];
    int top = -1, i, j, component = 0;

    printf("\nSTEP 9.4: STRONGLY CONNECTED COMPONENTS\n");
    print_line();

    if (n < 1 || n > MAX_LOCATIONS) {
        printf("Invalid graph size.\n");
        return;
    }

    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            transpose[i][j] = adj[j][i];

    for (i = 0; i < n; i++)
        if (!visited[i])
            kosaraju_dfs1(adj, n, i, visited, stack, &top);

    for (i = 0; i < n; i++)
        visited[i] = 0;

    while (top >= 0) {
        int v = stack[top--];

        if (!visited[v]) {
            component++;
            printf("Component %d: ", component);
            kosaraju_dfs2(transpose, n, v, visited);
            printf("\n");
        }
    }

    printf("Total strongly connected components: %d\n", component);
}

/* =========================================================
   STEP 10: GRAPH COLORING USING BACKTRACKING
   ========================================================= */

/*
   Adjacent locations must have different colors.

   colors[v] = 0 means the vertex has not been colored.
   Colors are numbered 1 through m.

   This is a backtracking algorithm: if a color assignment
   leads to a conflict later, it tries another color.
*/

int is_safe_color(int vertex,
                  int adj[MAX_LOCATIONS][MAX_LOCATIONS],
                  int colors[], int color, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        if (adj[vertex][i] != 0 && colors[i] == color)
            return 0;
    }

    return 1;
}

int graph_coloring_backtrack(int vertex,
                             int adj[MAX_LOCATIONS][MAX_LOCATIONS],
                             int colors[], int n, int m)
{
    int color;

    if (vertex == n)
        return 1;

    for (color = 1; color <= m; color++) {
        if (is_safe_color(vertex, adj, colors, color, n)) {
            colors[vertex] = color;

            if (graph_coloring_backtrack(
                    vertex + 1, adj, colors, n, m))
                return 1;

            /* Backtrack when this assignment fails. */
            colors[vertex] = 0;
        }
    }

    return 0;
}

void graph_coloring(int adj[MAX_LOCATIONS][MAX_LOCATIONS],
                    int n, int m)
{
    int colors[MAX_LOCATIONS] = {0};
    int i;

    printf("\nSTEP 10: GRAPH COLORING USING BACKTRACKING\n");
    print_line();

    if (n < 1 || n > MAX_LOCATIONS || m < 1 || m > MAX_LOCATIONS) {
        printf("Invalid graph size or number of colors.\n");
        return;
    }

    if (graph_coloring_backtrack(0, adj, colors, n, m)) {
        printf("Valid coloring found using %d available colors:\n", m);

        for (i = 0; i < n; i++)
            printf("Location %d -> Color %d\n", i, colors[i]);
    } else {
        printf("No valid coloring exists with %d colors.\n", m);
    }
}

/* =========================================================
   MAIN: RUN PROJECT STEPS 0 TO 10
   ========================================================= */

int main(void)
{
    Robot robots[] = {
        {101, 0, 50, 90},
        {102, 2, 30, 75}
    };

    Task tasks[] = {
        {1, 1, 3, 20, 3, 5, -1},
        {2, 2, 4, 25, 2, 8, -1},
        {3, 0, 4, 15, 1, 4, -1}
    };

    int nr = (int)(sizeof(robots) / sizeof(robots[0]));
    int nt = (int)(sizeof(tasks) / sizeof(tasks[0]));
    Graph graph;
    int i, j;

    graph.vertices = 5;

    for (i = 0; i < graph.vertices; i++)
        for (j = 0; j < graph.vertices; j++)
            graph.adj[i][j] = (i == j) ? 0 : INF;

    graph.adj[0][1] = graph.adj[1][0] = 4;
    graph.adj[0][2] = graph.adj[2][0] = 2;
    graph.adj[1][2] = graph.adj[2][1] = 1;
    graph.adj[1][3] = graph.adj[3][1] = 5;
    graph.adj[2][4] = graph.adj[4][2] = 7;
    graph.adj[3][4] = graph.adj[4][3] = 3;

    printf("\n");
    print_line();
    printf("WAREHOUSE ROBOT PATH AND TASK PLANNER\n");
    printf("COMBINED DAA PROJECT: STEPS 0 TO 10\n");
    print_line();

    /* STEP 1 */
    display_robots(robots, nr);
    display_tasks(tasks, nt);
    display_graph(&graph);

    /* STEP 2.1 */
    {
        Task sorted[MAX_TASKS];

        memcpy(sorted, tasks, (size_t)nt * sizeof(Task));
        merge_sort_tasks(sorted, 0, nt - 1);

        printf("\nSTEP 2.1: MERGE SORT BY PRIORITY\n");
        display_tasks(sorted, nt);
    }

    /* STEPS 2.2 AND 2.3 */
    {
        Task sorted[MAX_TASKS];
        int target = 2;
        int result;

        memcpy(sorted, tasks, (size_t)nt * sizeof(Task));
        quick_sort_tasks(sorted, 0, nt - 1);

        printf("\nSTEP 2.2: QUICK SORT BY TASK ID\n");
        display_tasks(sorted, nt);

        result = binary_search_task(sorted, nt, target);

        printf("\nSTEP 2.3: BINARY SEARCH\n");

        if (result >= 0)
            printf("Task %d found at index %d.\n", target, result);
        else
            printf("Task %d not found.\n", target);
    }

    /* STEP 2.4 */
    {
        int workload[] = {4, -2, 3, 5, -1, 2};
        int n = (int)(sizeof(workload) / sizeof(workload[0]));

        printf("\nSTEP 2.4: KADANE'S ALGORITHM\n");
        printf("Maximum subarray sum: %d\n",
               kadane_max_subarray(workload, n));
    }

    /* STEP 3 */
    {
        Robot robot_copy[MAX_ROBOTS];
        Task task_copy[MAX_TASKS];

        memcpy(robot_copy, robots, (size_t)nr * sizeof(Robot));
        memcpy(task_copy, tasks, (size_t)nt * sizeof(Task));

        greedy_task_allocation(robot_copy, nr, task_copy, nt);
    }

    /* STEPS 5.1 TO 5.5 */
    dijkstra(&graph, 0);
    bellman_ford(&graph, 0);
    floyd_warshall(&graph);
    prim_mst(&graph);
    kruskal_mst(&graph);

    /* STEPS 6.1 AND 6.2 */
    {
        Activity activities[] = {
            {1, 1, 3},
            {2, 2, 5},
            {3, 4, 7},
            {4, 6, 9},
            {5, 8, 10}
        };

        int n = (int)(sizeof(activities) / sizeof(activities[0]));
        Activity selection_copy[5];

        memcpy(selection_copy, activities, sizeof(activities));
        activity_selection(selection_copy, n);
        interval_partitioning(activities, n);
    }

    /* STEP 6.3 */
    {
        char chars[] = {'A', 'B', 'C', 'D', 'E', 'F'};
        int freq[] = {5, 9, 12, 13, 16, 45};

        huffman_coding(chars, freq, 6);
    }

    /* STEP 7.1 */
    {
        int weights[] = {10, 20, 30, 15};
        int values[] = {60, 100, 120, 70};

        printf("\nSTEP 7.1: 0/1 KNAPSACK\n");
        printf("Maximum value: %d\n",
               knapsack_01(weights, values, 4, 50));
    }

    /* STEP 7.2 */
    {
        const char *a = "ROBOTTASK";
        const char *b = "TASKROBOT";

        printf("\nSTEP 7.2: LONGEST COMMON SUBSEQUENCE\n");
        printf("String 1: %s\nString 2: %s\n", a, b);
        printf("LCS length: %d\n", lcs_length(a, b));
    }

    /* STEP 7.3 */
    {
        int dims[] = {10, 30, 5, 60};

        printf("\nSTEP 7.3: MATRIX CHAIN MULTIPLICATION\n");
        printf("Minimum multiplications: %lld\n",
               matrix_chain_multiplication(dims, 3));
    }

    /* STEP 7.4 */
    {
        int keys[] = {10, 20, 30, 40};
        int freq[] = {4, 2, 6, 3};

        printf("\nSTEP 7.4: OPTIMAL BINARY SEARCH TREE\n");
        optimal_bst(keys, freq, 4);
    }

    /* STEP 8.1 */
    n_queens(4);

    /* STEP 8.2 */
    {
        int values[] = {3, 4, 5, 2, 1};
        subset_sum(values, 5, 9);
    }

    /* STEP 8.3 */
    {
        int tsp_cost[MAX_LOCATIONS][MAX_LOCATIONS] = {
            {0, 10, 15, 20},
            {10, 0, 35, 25},
            {15, 35, 0, 30},
            {20, 25, 30, 0}
        };

        tsp_solve(tsp_cost, 4);
    }

    /* STEP 9.1 */
    {
        int heuristic[MAX_LOCATIONS] = {7, 5, 7, 3, 0};

        a_star(&graph, 0, 4, heuristic);
    }

    /* STEP 9.2 */
    {
        int capacity[MAX_FLOW_VERTICES][MAX_FLOW_VERTICES] = {
            {0, 16, 13, 0, 0, 0},
            {0, 0, 10, 12, 0, 0},
            {0, 4, 0, 0, 14, 0},
            {0, 0, 9, 0, 0, 20},
            {0, 0, 0, 7, 0, 4},
            {0, 0, 0, 0, 0, 0}
        };

        int max_flow;

        printf("\nSTEP 9.2: FORD-FULKERSON MAXIMUM FLOW\n");
        print_line();

        max_flow = ford_fulkerson(capacity, 6, 0, 5);

        if (max_flow >= 0)
            printf("Maximum flow from source 0 to sink 5: %d\n",
                   max_flow);
    }

    /* STEP 9.3 */
    {
        int dag[MAX_LOCATIONS][MAX_LOCATIONS] = {{0}};

        dag[5][2] = 1;
        dag[5][0] = 1;
        dag[4][0] = 1;
        dag[4][1] = 1;
        dag[2][3] = 1;
        dag[3][1] = 1;

        topological_sort(dag, 6);
    }

    /* STEP 9.4 */
    {
        int directed[MAX_LOCATIONS][MAX_LOCATIONS] = {{0}};

        directed[0][1] = 1;
        directed[1][2] = 1;
        directed[2][0] = 1;
        directed[1][3] = 1;
        directed[3][4] = 1;
        directed[4][3] = 1;

        kosaraju_scc(directed, 5);
    }

    /* =====================================================
       STEP 10: GRAPH COLORING
       ===================================================== */

    {
        int coloring_graph[MAX_LOCATIONS][MAX_LOCATIONS] = {{0}};

        /*
           Example warehouse layout:
           Location 0 connects to 1 and 2.
           Location 1 connects to 0, 2 and 3.
           Location 2 connects to 0, 1 and 3.
           Location 3 connects to 1 and 2.
        */

        coloring_graph[0][1] = coloring_graph[1][0] = 1;
        coloring_graph[0][2] = coloring_graph[2][0] = 1;
        coloring_graph[1][2] = coloring_graph[2][1] = 1;
        coloring_graph[1][3] = coloring_graph[3][1] = 1;
        coloring_graph[2][3] = coloring_graph[3][2] = 1;

        graph_coloring(coloring_graph, 4, 3);
    }

    printf("\n");
    print_line();
    printf("WAREHOUSE ROBOT PLANNER EXECUTION FINISHED\n");
    print_line();

    return 0;
}

 


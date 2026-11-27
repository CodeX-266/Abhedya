#ifndef ROUTING_H
#define ROUTING_H

#include <Arduino.h>
#include <LoRa.h>

// ============================================================
// CONFIGURATION
// ============================================================

#ifndef MAX_NEIGHBORS
#define MAX_NEIGHBORS 6
#endif

#ifndef MAX_NODES
#define MAX_NODES 10
#endif

#ifndef INVALID_NODE
#define INVALID_NODE 255
#endif

#ifndef ROUTE_INF
#define ROUTE_INF 255
#endif

#ifndef DEFAULT_DATA_TTL
#define DEFAULT_DATA_TTL 8
#endif

#ifndef DEFAULT_ACK_TTL
#define DEFAULT_ACK_TTL 8
#endif

#ifndef ACK_TIMEOUT_MS
#define ACK_TIMEOUT_MS 2000UL
#endif

#ifndef BEACON_INTERVAL_MS
#define BEACON_INTERVAL_MS 5000UL
#endif

#ifndef BEACON_GUARD_MS
#define BEACON_GUARD_MS 700UL
#endif

#ifndef BEACON_JITTER_MS
#define BEACON_JITTER_MS 1000UL
#endif

#ifndef BEACON_INITIAL_OFFSET_MS
#define BEACON_INITIAL_OFFSET_MS 1200UL
#endif

// Node is considered gone after roughly 3 missed beacons.
#define BEACON_TIMEOUT_MS \
    ((BEACON_INTERVAL_MS * 3UL) + BEACON_JITTER_MS + 1000UL)

// Advertised topology information also expires.
#define TOPOLOGY_TIMEOUT_MS \
    ((BEACON_INTERVAL_MS * 3UL) + BEACON_JITTER_MS + 1000UL)

#define EWMA_ALPHA 0.30f
#define MISS_THRESHOLD 3

#define SEEN_PACKET_CACHE_SIZE 24
#define SEEN_PACKET_TIMEOUT_MS 30000UL

// ============================================================
// DATA STRUCTURES
// ============================================================

struct Neighbor
{
    uint8_t neighbor_id;

    float pdr;

    int8_t rssi;

    uint8_t consecutive_misses;

    bool is_jammed;

    uint32_t last_beacon_time;

    bool active;
};

struct RouteEntry
{
    uint8_t destination;

    uint8_t primary_next_hop;

    uint8_t backup_next_hop;

    uint8_t primary_cost;

    uint8_t backup_cost;

    uint16_t seq_number;

    bool primary_active;

    bool valid;
};

struct TopologyLink
{
    uint8_t node_a;

    uint8_t node_b;

    uint8_t cost;

    uint16_t seq_number;

    uint32_t last_update_time;

    bool valid;
};

struct SeenPacket
{
    uint8_t source;

    uint16_t sequence;

    uint32_t time;

    bool valid;
};

// ============================================================
// GLOBAL STATE
// ============================================================

static Neighbor neighbor_table[MAX_NEIGHBORS];

static RouteEntry route_table[MAX_NODES + 1];

static TopologyLink topology[
    MAX_NODES * MAX_NEIGHBORS
];

static uint16_t last_seq_from[
    MAX_NODES + 1
];

static uint8_t phase4Adjacency[
    MAX_NODES + 1
][
    MAX_NODES + 1
];

static uint8_t phase4Distance[
    MAX_NODES + 1
];

static uint8_t phase4NextHop[
    MAX_NODES + 1
];

static bool phase4Visited[
    MAX_NODES + 1
];

static SeenPacket seenPackets[
    SEEN_PACKET_CACHE_SIZE
];

// ============================================================
// RUNTIME
// ============================================================

static uint16_t myBeaconSequence = 0;

static uint16_t nextDataSequenceValue = 1;

static uint32_t nextBeaconDue = 0;

static uint32_t lastRadioTx = 0;

// ============================================================
// ACK WAIT STATE
// ============================================================

static bool waitingForAck = false;

static uint8_t waitingAckSource = INVALID_NODE;

static uint16_t waitingAckSequence = 0;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================

static void processReceivedPacket();
static void pqcHandlePacket(uint8_t *packet, int length);

static void processBeacon(
    uint8_t *packet,
    int length
);

static void sendBeacon();

static void scheduleNextBeacon();

static void routingCheckTimeouts();

static void phase4ClearAdjacency();

static void phase4BuildAdjacency();

static void phase4RunDijkstra();

static void phase4StoreRoutes();

static void phase4RecalculateRoutes();

static void phase4PrintAdjacency();

static void phase4PrintRoutes();

static uint8_t phase4GetNextHop(
    uint8_t destination
);

static void sendAck(
    uint8_t destination,
    uint16_t sequence
);

static bool sendDataAndWaitForAck(
    uint8_t destination,
    uint16_t sequence
);

static bool forwardDataPacket(
    uint8_t *packet,
    int length
);

static bool forwardAckPacket(
    uint8_t *packet,
    int length
);

// ============================================================
// INITIALIZE
// ============================================================

static void init_routing_tables()
{
    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        neighbor_table[i].neighbor_id = INVALID_NODE;
        neighbor_table[i].pdr = 1.0f;
        neighbor_table[i].rssi = 0;
        neighbor_table[i].consecutive_misses = 0;
        neighbor_table[i].is_jammed = false;
        neighbor_table[i].last_beacon_time = 0;
        neighbor_table[i].active = false;
    }

    for (int i = 0; i <= MAX_NODES; i++)
    {
        route_table[i].destination = i;
        route_table[i].primary_next_hop = INVALID_NODE;
        route_table[i].backup_next_hop = INVALID_NODE;
        route_table[i].primary_cost = ROUTE_INF;
        route_table[i].backup_cost = ROUTE_INF;
        route_table[i].seq_number = 0;
        route_table[i].primary_active = false;
        route_table[i].valid = false;

        last_seq_from[i] = 0;

        phase4Distance[i] = ROUTE_INF;
        phase4NextHop[i] = INVALID_NODE;
        phase4Visited[i] = false;
    }

    for (int i = 0; i < MAX_NODES * MAX_NEIGHBORS; i++)
    {
        topology[i].node_a = INVALID_NODE;
        topology[i].node_b = INVALID_NODE;
        topology[i].cost = ROUTE_INF;
        topology[i].seq_number = 0;
        topology[i].last_update_time = 0;
        topology[i].valid = false;
    }

    for (int i = 0; i < SEEN_PACKET_CACHE_SIZE; i++)
    {
        seenPackets[i].source = 0;
        seenPackets[i].sequence = 0;
        seenPackets[i].time = 0;
        seenPackets[i].valid = false;
    }

    phase4ClearAdjacency();
}

// ============================================================
// ADD / FIND NEIGHBOR
// ============================================================

static int findNeighbor(
    uint8_t nodeID
)
{
    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        if (neighbor_table[i].active &&
            neighbor_table[i].neighbor_id == nodeID)
        {
            return i;
        }
    }

    return -1;
}

static int addNeighbor(
    uint8_t nodeID
)
{
    if (nodeID == NODE_ID)
        return -1;

    int existing = findNeighbor(nodeID);

    if (existing >= 0)
    {
        neighbor_table[existing].last_beacon_time =
            millis();

        neighbor_table[existing].active = true;

        return existing;
    }

    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        if (!neighbor_table[i].active)
        {
            neighbor_table[i].neighbor_id = nodeID;
            neighbor_table[i].pdr = 1.0f;
            neighbor_table[i].rssi = 0;
            neighbor_table[i].consecutive_misses = 0;
            neighbor_table[i].is_jammed = false;
            neighbor_table[i].last_beacon_time = millis();
            neighbor_table[i].active = true;

            Serial.print("[ROUTING] NEW NEIGHBOR: Node ");
            Serial.println(nodeID);

            return i;
        }
    }

    Serial.println("[ROUTING] Neighbor table FULL");

    return -1;
}

// ============================================================
// NEIGHBOR COST
// ============================================================

static uint8_t getNeighborCost(
    const Neighbor &n
)
{
    if (!n.active)
        return ROUTE_INF;

    if (n.is_jammed)
        return ROUTE_INF;

    float pdr = n.pdr;

    if (pdr < 0.20f)
        pdr = 0.20f;

    float cost = 1.0f / pdr;

    if (cost > 254.0f)
        cost = 254.0f;

    if (cost < 1.0f)
        cost = 1.0f;

    return (uint8_t)(cost + 0.5f);
}

// ============================================================
// UPDATE PDR
// ============================================================

static void updatePDR(
    uint8_t nodeID,
    bool success
)
{
    int index = findNeighbor(nodeID);

    if (index < 0)
        return;

    Neighbor &n = neighbor_table[index];

    float sample = success ? 1.0f : 0.0f;

    n.pdr =
        (EWMA_ALPHA * sample) +
        ((1.0f - EWMA_ALPHA) * n.pdr);

    if (success)
    {
        n.consecutive_misses = 0;
    }
    else
    {
        if (n.consecutive_misses < 255)
            n.consecutive_misses++;

        if (n.consecutive_misses >= MISS_THRESHOLD)
        {
            n.is_jammed = true;

            Serial.print(
                "[ROUTING] Node "
            );

            Serial.print(nodeID);

            Serial.println(
                " marked unavailable"
            );
        }
    }

    phase4RecalculateRoutes();
}

// ============================================================
// UPDATE TOPOLOGY LINK
// ============================================================

static void updateTopologyLink(
    uint8_t nodeA,
    uint8_t nodeB,
    uint8_t cost,
    uint16_t sequence
)
{
    if (nodeA == nodeB)
        return;

    if (nodeA == NODE_ID)
    {
        // local links are handled by neighbor state
    }

    int freeIndex = -1;

    for (int i = 0;
         i < MAX_NODES * MAX_NEIGHBORS;
         i++)
    {
        if (topology[i].valid &&
            topology[i].node_a == nodeA &&
            topology[i].node_b == nodeB)
        {
            // Ignore an older advertisement.
            if (sequence < topology[i].seq_number)
                return;

            topology[i].cost = cost;
            topology[i].seq_number = sequence;
            topology[i].last_update_time = millis();

            topology[i].valid = true;

            return;
        }

        if (!topology[i].valid &&
            freeIndex < 0)
        {
            freeIndex = i;
        }
    }

    if (freeIndex >= 0)
    {
        topology[freeIndex].node_a = nodeA;
        topology[freeIndex].node_b = nodeB;
        topology[freeIndex].cost = cost;
        topology[freeIndex].seq_number = sequence;
        topology[freeIndex].last_update_time = millis();
        topology[freeIndex].valid = true;
    }
}

// ============================================================
// REMOVE TOPOLOGY LINKS INVOLVING NODE
// ============================================================

static bool removeTopologyForNode(
    uint8_t nodeID
)
{
    bool changed = false;

    for (int i = 0;
         i < MAX_NODES * MAX_NEIGHBORS;
         i++)
    {
        if (!topology[i].valid)
            continue;

        if (topology[i].node_a == nodeID ||
            topology[i].node_b == nodeID)
        {
            Serial.print(
                "[TOPOLOGY] Removing link "
            );

            Serial.print(topology[i].node_a);

            Serial.print(" -> ");

            Serial.println(topology[i].node_b);

            topology[i].valid = false;

            changed = true;
        }
    }

    return changed;
}

// ============================================================
// TIMEOUT CHECK
// ============================================================

static void routingCheckTimeouts()
{
    uint32_t now = millis();

    bool changed = false;

    // --------------------------------------------------------
    // Direct neighbor timeout
    // --------------------------------------------------------

    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        if (!neighbor_table[i].active)
            continue;

        uint32_t age =
            now - neighbor_table[i].last_beacon_time;

        if (age >= BEACON_TIMEOUT_MS)
        {
            uint8_t deadNode =
                neighbor_table[i].neighbor_id;

            Serial.print(
                "[TIMEOUT] Node "
            );

            Serial.print(deadNode);

            Serial.println(
                " beacon expired"
            );

            neighbor_table[i].active = false;
            neighbor_table[i].is_jammed = false;
            neighbor_table[i].consecutive_misses = 0;
            neighbor_table[i].neighbor_id =
                INVALID_NODE;

            if (removeTopologyForNode(deadNode))
                changed = true;

            changed = true;
        }
    }

    // --------------------------------------------------------
    // Advertised topology timeout
    // --------------------------------------------------------

    for (int i = 0;
         i < MAX_NODES * MAX_NEIGHBORS;
         i++)
    {
        if (!topology[i].valid)
            continue;

        if (topology[i].node_a == NODE_ID)
            continue;

        uint32_t age =
            now - topology[i].last_update_time;

        if (age >= TOPOLOGY_TIMEOUT_MS)
        {
            Serial.print(
                "[TIMEOUT] Stale topology: "
            );

            Serial.print(
                topology[i].node_a
            );

            Serial.print(" -> ");

            Serial.println(
                topology[i].node_b
            );

            topology[i].valid = false;

            changed = true;
        }
    }

    if (changed)
    {
        Serial.println(
            "[ROUTING] Topology changed -> recalculating"
        );

        phase4RecalculateRoutes();
    }
}

// ============================================================
// PHASE 4 CLEAR ADJACENCY
// ============================================================

static void phase4ClearAdjacency()
{
    for (int i = 0; i <= MAX_NODES; i++)
    {
        for (int j = 0; j <= MAX_NODES; j++)
        {
            phase4Adjacency[i][j] =
                ROUTE_INF;
        }

        phase4Adjacency[i][i] = 0;
    }
}

// ============================================================
// PHASE 4 BUILD ADJACENCY
// ============================================================

static void phase4BuildAdjacency()
{
    phase4ClearAdjacency();

    // --------------------------------------------------------
    // Local direct links
    // --------------------------------------------------------

    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        if (!neighbor_table[i].active)
            continue;

        uint8_t n =
            neighbor_table[i].neighbor_id;

        if (n == INVALID_NODE ||
            n > MAX_NODES)
            continue;

        uint8_t cost =
            getNeighborCost(
                neighbor_table[i]
            );

        if (cost == ROUTE_INF)
            continue;

        phase4Adjacency[NODE_ID][n] = cost;

        phase4Adjacency[n][NODE_ID] = cost;
    }

    // --------------------------------------------------------
    // Advertised topology
    // --------------------------------------------------------

    for (int i = 0;
         i < MAX_NODES * MAX_NEIGHBORS;
         i++)
    {
        if (!topology[i].valid)
            continue;

        uint8_t a =
            topology[i].node_a;

        uint8_t b =
            topology[i].node_b;

        uint8_t cost =
            topology[i].cost;

        if (a == INVALID_NODE ||
            b == INVALID_NODE ||
            a == 0 ||
            b == 0 ||
            a > MAX_NODES ||
            b > MAX_NODES)
            continue;

        if (cost == ROUTE_INF)
            continue;

        if (phase4Adjacency[a][b] == ROUTE_INF ||
            cost < phase4Adjacency[a][b])
        {
            phase4Adjacency[a][b] = cost;
        }

        if (phase4Adjacency[b][a] == ROUTE_INF ||
            cost < phase4Adjacency[b][a])
        {
            phase4Adjacency[b][a] = cost;
        }
    }
}

// ============================================================
// DIJKSTRA
// ============================================================

static void phase4RunDijkstra()
{
    for (int i = 0; i <= MAX_NODES; i++)
    {
        phase4Distance[i] = ROUTE_INF;
        phase4NextHop[i] = INVALID_NODE;
        phase4Visited[i] = false;
    }

    phase4Distance[NODE_ID] = 0;

    // --------------------------------------------------------
    // Standard Dijkstra
    // --------------------------------------------------------

    for (int iteration = 0;
         iteration < MAX_NODES;
         iteration++)
    {
        uint8_t current =
            INVALID_NODE;

        uint8_t best =
            ROUTE_INF;

        for (int node = 1;
             node <= MAX_NODES;
             node++)
        {
            if (phase4Visited[node])
                continue;

            if (phase4Distance[node] < best)
            {
                best =
                    phase4Distance[node];

                current =
                    node;
            }
        }

        if (current == INVALID_NODE)
            break;

        phase4Visited[current] = true;

        for (int neighbor = 1;
             neighbor <= MAX_NODES;
             neighbor++)
        {
            uint8_t edge =
                phase4Adjacency[current][neighbor];

            if (edge == ROUTE_INF)
                continue;

            if (phase4Distance[current] == ROUTE_INF)
                continue;

            uint16_t candidate =
                (uint16_t)phase4Distance[current] +
                (uint16_t)edge;

            if (candidate >= ROUTE_INF)
                continue;

            if (candidate <
                phase4Distance[neighbor])
            {
                phase4Distance[neighbor] =
                    (uint8_t)candidate;

                // ------------------------------------------------
                // First hop
                // ------------------------------------------------

                if (current == NODE_ID)
                {
                    phase4NextHop[neighbor] =
                        neighbor;
                }
                else
                {
                    phase4NextHop[neighbor] =
                        phase4NextHop[current];
                }
            }
        }
    }
}

// ============================================================
// STORE ROUTES
// ============================================================

static void phase4StoreRoutes()
{
    for (int destination = 1;
         destination <= MAX_NODES;
         destination++)
    {
        route_table[destination].destination =
            destination;

        route_table[destination].primary_next_hop =
            INVALID_NODE;

        route_table[destination].backup_next_hop =
            INVALID_NODE;

        route_table[destination].primary_cost =
            ROUTE_INF;

        route_table[destination].backup_cost =
            ROUTE_INF;

        route_table[destination].seq_number = 0;

        route_table[destination].primary_active =
            false;

        route_table[destination].valid =
            false;

        if (destination == NODE_ID)
            continue;

        if (phase4Distance[destination] ==
            ROUTE_INF)
            continue;

        uint8_t hop =
            phase4NextHop[destination];

        if (hop == INVALID_NODE)
            continue;

        route_table[destination].primary_next_hop =
            hop;

        route_table[destination].primary_cost =
            phase4Distance[destination];

        route_table[destination].primary_active =
            true;

        route_table[destination].valid =
            true;
    }
}

// ============================================================
// RECALCULATE
// ============================================================

static void phase4RecalculateRoutes()
{
    phase4BuildAdjacency();

    phase4RunDijkstra();

    phase4StoreRoutes();
}

// ============================================================
// GET NEXT HOP
// ============================================================

static uint8_t phase4GetNextHop(
    uint8_t destination
)
{
    if (destination == NODE_ID)
        return INVALID_NODE;

    if (destination == 0 ||
        destination > MAX_NODES)
        return INVALID_NODE;

    if (!route_table[destination].valid)
        return INVALID_NODE;

    if (!route_table[destination].primary_active)
        return INVALID_NODE;

    return route_table[destination].primary_next_hop;
}

// ============================================================
// PRINT NEIGHBORS
// ============================================================

static void print_neighbor_table()
{
    Serial.println();
    Serial.println(
        "========== NEIGHBOR TABLE =========="
    );

    bool found = false;

    for (int i = 0; i < MAX_NEIGHBORS; i++)
    {
        if (!neighbor_table[i].active)
            continue;

        found = true;

        Serial.print("Node ");
        Serial.print(
            neighbor_table[i].neighbor_id
        );

        Serial.print(
            " | PDR="
        );

        Serial.print(
            neighbor_table[i].pdr,
            2
        );

        Serial.print(
            " | RSSI="
        );

        Serial.print(
            neighbor_table[i].rssi
        );

        Serial.print(
            " | jam="
        );

        Serial.print(
            neighbor_table[i].is_jammed
            ? "YES"
            : "NO"
        );

        Serial.print(
            " | age="
        );

        Serial.print(
            millis() -
            neighbor_table[i].last_beacon_time
        );

        Serial.println("ms");
    }

    if (!found)
    {
        Serial.println(
            "No active neighbors"
        );
    }

    Serial.println(
        "===================================="
    );
}

// ============================================================
// PRINT TOPOLOGY
// ============================================================

static void printTopologyTable()
{
    Serial.println();
    Serial.println(
        "========== TOPOLOGY TABLE =========="
    );

    bool found = false;

    for (int i = 0;
         i < MAX_NODES * MAX_NEIGHBORS;
         i++)
    {
        if (!topology[i].valid)
            continue;

        found = true;

        Serial.print(
            topology[i].node_a
        );

        Serial.print(
            " -> "
        );

        Serial.print(
            topology[i].node_b
        );

        Serial.print(
            " | cost="
        );

        Serial.print(
            topology[i].cost
        );

        Serial.print(
            " | age="
        );

        Serial.print(
            millis() -
            topology[i].last_update_time
        );

        Serial.println("ms");
    }

    if (!found)
    {
        Serial.println(
            "No active topology links"
        );
    }

    Serial.println(
        "===================================="
    );
}

// ============================================================
// PRINT ADJACENCY
// ============================================================

static void phase4PrintAdjacency()
{
    Serial.println();
    Serial.println(
        "========== ADJACENCY MATRIX =========="
    );

    Serial.print("    ");

    for (int i = 1;
         i <= MAX_NODES;
         i++)
    {
        Serial.printf(
            "%3d ",
            i
        );
    }

    Serial.println();

    for (int i = 1;
         i <= MAX_NODES;
         i++)
    {
        Serial.printf(
            "%3d ",
            i
        );

        for (int j = 1;
             j <= MAX_NODES;
             j++)
        {
            if (phase4Adjacency[i][j] ==
                ROUTE_INF)
            {
                Serial.print("INF ");
            }
            else
            {
                Serial.printf(
                    "%3d ",
                    phase4Adjacency[i][j]
                );
            }
        }

        Serial.println();
    }

    Serial.println(
        "======================================"
    );
}

// ============================================================
// PRINT ROUTES
// ============================================================

static void phase4PrintRoutes()
{
    Serial.println();
    Serial.println(
        "============= ROUTE TABLE ============"
    );

    bool found = false;

    for (int destination = 1;
         destination <= MAX_NODES;
         destination++)
    {
        if (destination == NODE_ID)
            continue;

        if (!route_table[destination].valid)
            continue;

        found = true;

        Serial.print(
            "Dest "
        );

        Serial.print(
            destination
        );

        Serial.print(
            " | Next Hop="
        );

        Serial.print(
            route_table[destination].primary_next_hop
        );

        Serial.print(
            " | Cost="
        );

        Serial.println(
            route_table[destination].primary_cost
        );
    }

    if (!found)
    {
        Serial.println(
            "No reachable destinations"
        );
    }

    Serial.println(
        "======================================"
    );
}

// ============================================================
// BEACON TIMER
// ============================================================

static void routingStartBeaconTimer()
{
    nextBeaconDue =
        millis() +
        BEACON_INITIAL_OFFSET_MS +
        ((uint32_t)(NODE_ID - 1) * 700UL) +
        random(
            0,
            BEACON_JITTER_MS + 1
        );
}

// ============================================================
// SCHEDULE NEXT BEACON
// ============================================================

static void scheduleNextBeacon()
{
    uint32_t jitter =
        random(
            0,
            BEACON_JITTER_MS + 1
        );

    nextBeaconDue =
        millis() +
        BEACON_INTERVAL_MS +
        jitter;
}

// ============================================================
// BEACON TASK
// ============================================================

static void routingBeaconTask()
{
    if ((int32_t)(
            millis() -
            nextBeaconDue
        ) >= 0)
    {
        if (millis() - lastRadioTx >=
            BEACON_GUARD_MS)
        {
            sendBeacon();

            scheduleNextBeacon();
        }
    }
}

// ============================================================
// SEND BEACON
// ============================================================

static void sendBeacon()
{
    myBeaconSequence++;

    uint8_t buffer[
        BEACON_MAX_SIZE
    ];

    int pos = 0;

    buffer[pos++] =
        PACKET_BEACON;

    buffer[pos++] =
        PROTOCOL_VERSION;

    buffer[pos++] =
        NODE_ID;

    buffer[pos++] =
        (myBeaconSequence >> 8) & 0xFF;

    buffer[pos++] =
        myBeaconSequence & 0xFF;

    int countPosition =
        pos++;

    int count = 0;

    // --------------------------------------------------------
    // Advertise our currently active direct neighbors.
    // --------------------------------------------------------

    for (int i = 0;
         i < MAX_NEIGHBORS;
         i++)
    {
        if (!neighbor_table[i].active)
            continue;

        if (millis() -
            neighbor_table[i].last_beacon_time >=
            BEACON_TIMEOUT_MS)
            continue;

        if (pos + 2 >
            BEACON_MAX_SIZE)
            break;

        uint8_t node =
            neighbor_table[i].neighbor_id;

        uint8_t cost =
            getNeighborCost(
                neighbor_table[i]
            );

        if (cost == ROUTE_INF)
            continue;

        buffer[pos++] =
            node;

        buffer[pos++] =
            cost;

        count++;
    }

    buffer[countPosition] =
        (uint8_t)count;

    LoRa.idle();

    LoRa.beginPacket();

    LoRa.write(
        buffer,
        pos
    );

    int result =
        LoRa.endPacket();

    lastRadioTx =
        millis();

    LoRa.receive();

    Serial.print(
        "[BEACON TX] Node "
    );

    Serial.print(NODE_ID);

    Serial.print(
        " | neighbors="
    );

    Serial.print(count);

    Serial.print(
        " | result="
    );

    Serial.println(result);
}

// ============================================================
// PROCESS BEACON
// ============================================================

static void processBeacon(
    uint8_t *packet,
    int length
)
{
    if (length < BEACON_HEADER_SIZE)
        return;

    uint8_t sender =
        packet[2];

    if (sender == NODE_ID ||
        sender == 0 ||
        sender > MAX_NODES)
        return;

    uint16_t sequence =
        ((uint16_t)packet[3] << 8) |
        packet[4];

    uint8_t count =
        packet[5];

    if (sequence <= last_seq_from[sender])
    {
        // Still refresh direct liveness.
        int index =
            addNeighbor(sender);

        if (index >= 0)
        {
            neighbor_table[index].last_beacon_time =
                millis();

            neighbor_table[index].active =
                true;

            neighbor_table[index].rssi =
                (int8_t)LoRa.packetRssi();
        }

        return;
    }

    last_seq_from[sender] =
        sequence;

    int index =
        addNeighbor(sender);

    if (index >= 0)
    {
        neighbor_table[index].last_beacon_time =
            millis();

        neighbor_table[index].active =
            true;

        neighbor_table[index].rssi =
            (int8_t)LoRa.packetRssi();

        // Hearing a beacon means the neighbor
        // is currently alive.
        neighbor_table[index].consecutive_misses =
            0;

        neighbor_table[index].is_jammed =
            false;
    }

    // --------------------------------------------------------
    // Our direct link to sender.
    // --------------------------------------------------------

    if (index >= 0)
    {
        uint8_t localCost =
            getNeighborCost(
                neighbor_table[index]
            );

        if (localCost == ROUTE_INF)
            localCost = 1;

        updateTopologyLink(
            NODE_ID,
            sender,
            localCost,
            sequence
        );

        updateTopologyLink(
            sender,
            NODE_ID,
            localCost,
            sequence
        );
    }

    // --------------------------------------------------------
    // Parse sender's advertised neighbors.
    // --------------------------------------------------------

    int pos =
        BEACON_HEADER_SIZE;

    for (int i = 0;
         i < count;
         i++)
    {
        if (pos + 2 > length)
            break;

        uint8_t neighborID =
            packet[pos++];

        uint8_t cost =
            packet[pos++];

        if (neighborID == 0 ||
            neighborID > MAX_NODES ||
            neighborID == sender)
        {
            continue;
        }

        if (cost == ROUTE_INF)
            continue;

        updateTopologyLink(
            sender,
            neighborID,
            cost,
            sequence
        );
    }

    phase4RecalculateRoutes();
}

// ============================================================
// SEEN PACKET CACHE
// ============================================================

static bool packetAlreadySeen(
    uint8_t source,
    uint16_t sequence
)
{
    uint32_t now = millis();

    for (int i = 0;
         i < SEEN_PACKET_CACHE_SIZE;
         i++)
    {
        if (!seenPackets[i].valid)
            continue;

        if (now -
            seenPackets[i].time >
            SEEN_PACKET_TIMEOUT_MS)
        {
            seenPackets[i].valid =
                false;

            continue;
        }

        if (seenPackets[i].source ==
                source &&
            seenPackets[i].sequence ==
                sequence)
        {
            return true;
        }
    }

    return false;
}

static void rememberPacket(
    uint8_t source,
    uint16_t sequence
)
{
    int slot = -1;

    uint32_t oldest =
        0xFFFFFFFFUL;

    for (int i = 0;
         i < SEEN_PACKET_CACHE_SIZE;
         i++)
    {
        if (!seenPackets[i].valid)
        {
            slot = i;
            break;
        }

        if (seenPackets[i].time <
            oldest)
        {
            oldest =
                seenPackets[i].time;

            slot = i;
        }
    }

    seenPackets[slot].source =
        source;

    seenPackets[slot].sequence =
        sequence;

    seenPackets[slot].time =
        millis();

    seenPackets[slot].valid =
        true;
}

// ============================================================
// SEND RAW PACKET
// ============================================================

static int sendRawPacket(
    uint8_t *packet,
    uint8_t length
)
{
    LoRa.idle();

    LoRa.beginPacket();

    LoRa.write(
        packet,
        length
    );

    int result =
        LoRa.endPacket();

    lastRadioTx =
        millis();

    LoRa.receive();

    return result;
}

// ============================================================
// SEND ACK
//
// ACK SOURCE      = destination node that received DATA
// ACK DESTINATION = original DATA source
// ============================================================

static void sendAck(
    uint8_t destination,
    uint16_t sequence
)
{
    uint8_t nextHop =
        phase4GetNextHop(
            destination
        );

    if (nextHop == INVALID_NODE)
    {
        Serial.print(
            "[ACK] NO ROUTE to Node "
        );

        Serial.println(
            destination
        );

        return;
    }

    uint8_t packet[
        ACK_PACKET_SIZE
    ];

    uint8_t length =
        buildAckPacket(
            packet,
            NODE_ID,
            destination,
            NODE_ID,
            nextHop,
            DEFAULT_ACK_TTL,
            sequence
        );

    int result =
        sendRawPacket(
            packet,
            length
        );

    Serial.print(
        "[ACK TX] "
    );

    Serial.print(NODE_ID);

    Serial.print(
        " -> "
    );

    Serial.print(nextHop);

    Serial.print(
        " | final="
    );

    Serial.print(destination);

    Serial.print(
        " | seq="
    );

    Serial.print(sequence);

    Serial.print(
        " | result="
    );

    Serial.println(result);
}

// ============================================================
// FORWARD DATA
// ============================================================

static bool forwardDataPacket(
    uint8_t *packet,
    int length
)
{
    if (length != DATA_PACKET_SIZE)
        return false;

    uint8_t source =
        packet[2];

    uint8_t destination =
        packet[3];

    uint8_t previousHop =
        packet[4];

    uint8_t nextHop =
        packet[5];

    uint8_t ttl =
        packet[6];

    uint16_t sequence =
        parseSequence(packet);

    if (nextHop != NODE_ID)
    {
        return false;
    }

    if (ttl <= 1)
    {
        Serial.println(
            "[DATA] TTL expired"
        );

        return false;
    }

    if (packetAlreadySeen(
            source,
            sequence))
    {
        Serial.println(
            "[DATA] Duplicate ignored"
        );

        return false;
    }

    rememberPacket(
        source,
        sequence
    );

    uint8_t newNextHop =
        phase4GetNextHop(
            destination
        );

    if (newNextHop == INVALID_NODE)
    {
        Serial.print(
            "[DATA] Forward failed - no route to "
        );

        Serial.println(
            destination
        );

        return false;
    }

    packet[4] =
        NODE_ID;

    packet[5] =
        newNextHop;

    packet[6] =
        ttl - 1;

    int result =
        sendRawPacket(
            packet,
            DATA_PACKET_SIZE
        );

    Serial.println();

    Serial.println(
        "---------- DATA FORWARD ----------"
    );

    Serial.print(
        "Source       : "
    );

    Serial.println(source);

    Serial.print(
        "Destination  : "
    );

    Serial.println(destination);

    Serial.print(
        "Previous Hop : "
    );

    Serial.println(previousHop);

    Serial.print(
        "Node         : "
    );

    Serial.println(NODE_ID);

    Serial.print(
        "Next Hop     : "
    );

    Serial.println(newNextHop);

    Serial.print(
        "TTL          : "
    );

    Serial.println(ttl - 1);

    Serial.print(
        "Sequence     : "
    );

    Serial.println(sequence);

    Serial.print(
        "TX result    : "
    );

    Serial.println(result);

    Serial.println(
        "-----------------------------------"
    );

    return result == 1;
}

// ============================================================
// FORWARD ACK
// ============================================================

static bool forwardAckPacket(
    uint8_t *packet,
    int length
)
{
    if (length != ACK_PACKET_SIZE)
        return false;

    uint8_t source =
        packet[2];

    uint8_t destination =
        packet[3];

    uint8_t previousHop =
        packet[4];

    uint8_t nextHop =
        packet[5];

    uint8_t ttl =
        packet[6];

    uint16_t sequence =
        parseSequence(packet);

    if (nextHop != NODE_ID)
        return false;

    if (ttl <= 1)
    {
        Serial.println(
            "[ACK] TTL expired"
        );

        return false;
    }

    uint8_t newNextHop =
        phase4GetNextHop(
            destination
        );

    if (newNextHop == INVALID_NODE)
    {
        Serial.print(
            "[ACK] Forward failed - no route to "
        );

        Serial.println(
            destination
        );

        return false;
    }

    packet[4] =
        NODE_ID;

    packet[5] =
        newNextHop;

    packet[6] =
        ttl - 1;

    int result =
        sendRawPacket(
            packet,
            ACK_PACKET_SIZE
        );

    Serial.println();

    Serial.println(
        "---------- ACK FORWARD ----------"
    );

    Serial.print(
        "ACK Source  : "
    );

    Serial.println(source);

    Serial.print(
        "ACK Dest    : "
    );

    Serial.println(destination);

    Serial.print(
        "Previous    : "
    );

    Serial.println(previousHop);

    Serial.print(
        "Node        : "
    );

    Serial.println(NODE_ID);

    Serial.print(
        "Next Hop    : "
    );

    Serial.println(newNextHop);

    Serial.print(
        "Sequence    : "
    );

    Serial.println(sequence);

    Serial.print(
        "TX result   : "
    );

    Serial.println(result);

    Serial.println(
        "----------------------------------"
    );

    return result == 1;
}

// ============================================================
// RECEIVE PACKETS
// ============================================================

static void processReceivedPacket()
{
    int packetSize =
        LoRa.parsePacket();

    if (packetSize <= 0)
        return;

    uint8_t packet[
        RX_MAX_SIZE
    ];

    int length = 0;

    while (
        LoRa.available() &&
        length < (int)sizeof(packet)
    )
    {
        packet[length++] =
            (uint8_t)LoRa.read();
    }

    if (length < 2)
        return;

    uint8_t type =
        packet[0];

    uint8_t version =
        packet[1];

    if (version != PROTOCOL_VERSION)
    {
        Serial.println(
            "[RX] Wrong protocol version"
        );

        return;
    }

    // ========================================================
    // BEACON
    // ========================================================

    if (type == PACKET_BEACON)
    {
        processBeacon(
            packet,
            length
        );

        return;
    }

    // ========================================================
    // DATA
    // ========================================================

    if (type == PACKET_DATA)
    {
        if (length != DATA_PACKET_SIZE)
        {
            Serial.println(
                "[RX] Invalid DATA length"
            );

            return;
        }

        uint8_t source =
            packet[2];

        uint8_t destination =
            packet[3];

        uint8_t previousHop =
            packet[4];

        uint8_t nextHop =
            packet[5];

        uint8_t ttl =
            packet[6];

        uint16_t sequence =
            parseSequence(packet);

        if (nextHop != NODE_ID)
            return;

        // ----------------------------------------------------
        // DATA reached final destination.
        // ----------------------------------------------------

        if (destination == NODE_ID)
        {
            if (source == NODE_ID)
                return;

            if (packetAlreadySeen(
                    source,
                    sequence))
            {
                Serial.println(
                    "[DATA] Duplicate destination packet ignored"
                );

                return;
            }

            rememberPacket(
                source,
                sequence
            );

            int8_t rssi =
                (int8_t)LoRa.packetRssi();

            Serial.println();

            Serial.println(
                "========== DATA DELIVERED =========="
            );

            Serial.print(
                "Source       : "
            );

            Serial.println(source);

            Serial.print(
                "Destination  : "
            );

            Serial.println(destination);

            Serial.print(
                "Previous Hop : "
            );

            Serial.println(previousHop);

            Serial.print(
                "Node         : "
            );

            Serial.println(NODE_ID);

            Serial.print(
                "Sequence     : "
            );

            Serial.println(sequence);

            Serial.print(
                "TTL          : "
            );

            Serial.println(ttl);

            Serial.print(
                "RSSI         : "
            );

            Serial.println(rssi);

            Serial.println(
                "===================================="
            );

            addNeighbor(previousHop);

            // Send end-to-end ACK back to source.
            sendAck(
                source,
                sequence
            );

            return;
        }

        // ----------------------------------------------------
        // Not destination -> forward.
        // ----------------------------------------------------

        forwardDataPacket(
            packet,
            length
        );

        return;
    }

    // ========================================================
    // ACK
    // ========================================================

    if (type == PACKET_ACK)
    {
        if (length != ACK_PACKET_SIZE)
        {
            Serial.println(
                "[RX] Invalid ACK length"
            );

            return;
        }

        uint8_t source =
            packet[2];

        uint8_t destination =
            packet[3];

        uint8_t previousHop =
            packet[4];

        uint8_t nextHop =
            packet[5];

        uint8_t ttl =
            packet[6];

        uint16_t sequence =
            parseSequence(packet);

        if (nextHop != NODE_ID)
            return;

        // ----------------------------------------------------
        // ACK reached original source.
        // ----------------------------------------------------

        if (destination == NODE_ID)
        {
            if (waitingForAck &&
                source == waitingAckSource &&
                sequence == waitingAckSequence)
            {
                waitingForAck = false;

                Serial.println();

                Serial.println(
                    "========== ACK RECEIVED =========="
                );

                Serial.print(
                    "ACK from Node : "
                );

                Serial.println(source);

                Serial.print(
                    "Sequence      : "
                );

                Serial.println(sequence);

                Serial.print(
                    "Previous Hop  : "
                );

                Serial.println(previousHop);

                Serial.println(
                    "=================================="
                );
            }

            return;
        }

        // ----------------------------------------------------
        // ACK must continue toward original source.
        // ----------------------------------------------------

        forwardAckPacket(
            packet,
            length
        );

        return;
    }

    // ========================================================
    // PQC / SECURE MESSAGING (handled in main sketch)
    // ========================================================

    if (type >= PACKET_PQC_FIRST &&
        type <= PACKET_PQC_LAST)
    {
        pqcHandlePacket(packet, length);
        return;
    }
}

// ============================================================
// SEND DATA + WAIT FOR END-TO-END ACK
// ============================================================

static bool sendDataAndWaitForAck(
    uint8_t destination,
    uint16_t sequence
)
{
    uint8_t nextHop =
        phase4GetNextHop(
            destination
        );

    if (nextHop == INVALID_NODE)
    {
        Serial.println(
            "[DATA] NO ROUTE"
        );

        return false;
    }

    uint8_t packet[
        DATA_PACKET_SIZE
    ];

    uint8_t length =
        buildDataPacket(
            packet,
            NODE_ID,
            destination,
            NODE_ID,
            nextHop,
            DEFAULT_DATA_TTL,
            sequence
        );

    waitingForAck = true;

    waitingAckSource =
        destination;

    waitingAckSequence =
        sequence;

    int result =
        sendRawPacket(
            packet,
            length
        );

    Serial.println();

    Serial.println(
        "========== DATA TX =========="
    );

    Serial.print(
        "Source       : "
    );

    Serial.println(NODE_ID);

    Serial.print(
        "Destination  : "
    );

    Serial.println(destination);

    Serial.print(
        "Next Hop     : "
    );

    Serial.println(nextHop);

    Serial.print(
        "TTL          : "
    );

    Serial.println(DEFAULT_DATA_TTL);

    Serial.print(
        "Sequence     : "
    );

    Serial.print(sequence);

    Serial.print(
        " | TX result="
    );

    Serial.println(result);

    Serial.println(
        "=============================="
    );

    if (result != 1)
    {
        waitingForAck = false;

        updatePDR(
            nextHop,
            false
        );

        return false;
    }

    uint32_t start =
        millis();

    while (
        millis() - start <
        ACK_TIMEOUT_MS
    )
    {
        routingCheckTimeouts();

        int packetSize =
            LoRa.parsePacket();

        if (packetSize <= 0)
        {
            delay(2);
            continue;
        }

        uint8_t rx[
            BEACON_MAX_SIZE
        ];

        int rxLength = 0;

        while (
            LoRa.available() &&
            rxLength < (int)sizeof(rx)
        )
        {
            rx[rxLength++] =
                (uint8_t)LoRa.read();
        }

        if (rxLength < 2)
            continue;

        uint8_t type =
            rx[0];

        uint8_t version =
            rx[1];

        if (version != PROTOCOL_VERSION)
            continue;

        if (type == PACKET_BEACON)
        {
            processBeacon(
                rx,
                rxLength
            );

            continue;
        }

        if (type != PACKET_ACK)
            continue;

        if (rxLength != ACK_PACKET_SIZE)
            continue;

        uint8_t ackSource =
            rx[2];

        uint8_t ackDestination =
            rx[3];

        uint16_t ackSequence =
            parseSequence(rx);

        if (ackDestination == NODE_ID &&
            ackSource == destination &&
            ackSequence == sequence)
        {
            waitingForAck = false;

            updatePDR(
                nextHop,
                true
            );

            Serial.println();

            Serial.println(
                "========== END-TO-END SUCCESS =========="
            );

            Serial.print(
                "Message: "
            );

            Serial.print(NODE_ID);

            Serial.print(
                " -> "
            );

            Serial.println(destination);

            Serial.print(
                "Sequence: "
            );

            Serial.println(sequence);

            Serial.println(
                "ACK received successfully."
            );

            Serial.println(
                "========================================="
            );

            return true;
        }

        // If ACK belongs to this node but isn't ours,
        // ignore it.
    }

    waitingForAck = false;

    updatePDR(
        nextHop,
        false
    );

    Serial.println();

    Serial.println(
        "[RESULT] END-TO-END FAILED"
    );

    Serial.println(
        "No matching ACK received."
    );

    return false;
}

// ============================================================
// NEXT DATA SEQUENCE
// ============================================================

static uint16_t routingNextDataSequence()
{
    return nextDataSequenceValue++;
}

// ============================================================
// OPTIONAL COMMAND HELP
// ============================================================

static void routingPrintHelp()
{
    Serial.println();
    Serial.println(
        "========== COMMANDS =========="
    );

    Serial.println(
        "n = neighbor table"
    );

    Serial.println(
        "t = topology table"
    );

    Serial.println(
        "m = adjacency matrix"
    );

    Serial.println(
        "r = route table"
    );

    Serial.println(
        "h = help"
    );

    Serial.println(
        "Enter a number to send DATA"
    );

    Serial.println(
        "=============================="
    );
}

#endif
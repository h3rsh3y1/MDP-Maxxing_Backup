#include "astar.h"
#include <string.h>   // memset, memcpy
#include <stdlib.h>   // abs

// ---- tiny A* (4-neighbour, manhattan) ---------------------------------------
typedef struct { int f,g; int8_t x,y; int16_t parent; uint8_t used; } Node;
#define IDX(x,y,w) ((y)*(w)+(x))
#define INF 0x3fffffff

static int h_cost(int x,int y,int gx,int gy){ return abs(gx-x)+abs(gy-y); }

int astar_plan(const uint8_t *grid, int w, int h, Cell s, Cell g, Path *out){
    if (!out || !grid) return -1;
    out->length = 0;
    const int N = w*h;
    static Node nodes[MAX_PATH_CELLS];
    if (N > MAX_PATH_CELLS) return -2;

    for (int i=0;i<N;i++){ nodes[i].f=nodes[i].g=INF; nodes[i].parent=-1; nodes[i].used=0; }

    int si = IDX(s.x,s.y,w), gi = IDX(g.x,g.y,w);
    nodes[si].g = 0;
    nodes[si].f = h_cost(s.x,s.y,g.x,g.y);
    nodes[si].x = s.x; nodes[si].y = s.y;
    nodes[si].used = 1; // in OPEN

    while (1){
        // find open node with lowest f
        int cur = -1, bestF = INF;
        for (int i=0;i<N;i++) if (nodes[i].used==1 && nodes[i].f < bestF){ bestF = nodes[i].f; cur=i; }
        if (cur < 0) return -3;            // no path
        if (cur == gi) break;              // reached

        nodes[cur].used = 2;               // move to CLOSED
        int x = cur%w, y=cur/w;
        const int dirs[4][2]={{1,0},{-1,0},{0,1},{0,-1}};
        for (int d=0; d<4; d++){
            int nx=x+dirs[d][0], ny=y+dirs[d][1];
            if (nx<0||ny<0||nx>=w||ny>=h) continue;
            if (grid[IDX(nx,ny,w)]) continue; // blocked
            int ni = IDX(nx,ny,w);
            int tentative_g = nodes[cur].g + 1;
            if (tentative_g < nodes[ni].g){
                nodes[ni].g = tentative_g;
                nodes[ni].f = tentative_g + h_cost(nx,ny,g.x,g.y);
                nodes[ni].parent = cur;
                nodes[ni].x = nx; nodes[ni].y = ny;
                if (nodes[ni].used==0) nodes[ni].used = 1; // add to OPEN
            }
        }
    }

    // reconstruct
    int path_rev[MAX_PATH_CELLS]; int k=0;
    for (int v=gi; v!=-1; v = nodes[v].parent) path_rev[k++]=v;
    // reverse into out
    out->length = 0;
    for (int i=k-1; i>=0; --i){
        int v = path_rev[i];
        out->waypoints[out->length++] = (Cell){ (int8_t)(v%w), (int8_t)(v/w) };
    }
    return 0;
}

// ---- motion glue -------------------------------------------------------------
#include "main.h"  // uses your moveCarStraight/Left90/Right90/finishCheck, etc.

static void turn_to(Heading *cur, Heading want){
    int diff = ((int)want - (int)*cur + 4) % 4;
    if (diff==1) { moveCarRight90(90); finishCheck(); }
    else if (diff==3){ moveCarLeft90(90); finishCheck(); }
    else if (diff==2){ moveCarRight90(90); finishCheck(); moveCarRight90(90); finishCheck(); }
    *cur = want;
}

void execute_path(const Path *p, Heading start_heading){
    if (!p || p->length<2) return;
    Heading hdg = start_heading;
    for (int i=1; i<p->length; ++i){
        Cell a = p->waypoints[i-1], b = p->waypoints[i];
        int dx = b.x - a.x, dy = b.y - a.y;
        Heading step_h = hdg;
        if (dx==1 && dy==0) step_h = FACE_E;
        else if (dx==-1&&dy==0) step_h = FACE_W;
        else if (dx==0 && dy==1) step_h = FACE_S;
        else if (dx==0 && dy==-1) step_h = FACE_N;
        turn_to(&hdg, step_h);
        moveCarStraight(CELL_CM); // cm per cell
        finishCheck();
    }
}

// ---- robust UART framing for PuTTY ------------------------------------------
#include <ctype.h>

extern UART_HandleTypeDef huart3;
extern volatile uint8_t rxBuffer[];
extern volatile uint16_t writeIndex, readIndex;

static int pop_byte(uint8_t *out){
    if (readIndex == writeIndex) return 0;
    *out = rxBuffer[readIndex];
    readIndex = (readIndex+1) % 256;
    return 1;
}

// Accepts frames like: <S F 030> or <SF030> (spaces ignored).
// key at [0], dir at [1], 3-digit magnitude at [2..4]
void rpi_serial_poll_and_dispatch(void){
    static uint8_t frame[16]; int n=0; int in_frame=0;
    uint8_t b;
    while (pop_byte(&b)){
        if (!in_frame){
            if (b=='<') { in_frame=1; n=0; }
            continue;
        }
        if (b=='>'){
            // compact: remove spaces
            uint8_t tmp[16]; int m=0;
            for (int i=0;i<n;i++) if (frame[i] != ' ') tmp[m++]=frame[i];
            if (m >= 5){  // K D d2 d1 d0
                // keep your existing API: ProcessCommand expects payload starting at key
                ProcessCommand(tmp, m);
            }
            in_frame=0; n=0;
            continue;
        }
        if (n < (int)sizeof(frame)) frame[n++] = b;
    }
}

/* C interface: the only surface the iOS app sees. */
#ifndef IRAG_API_H
#define IRAG_API_H
#ifdef __cplusplus
extern "C" {
#endif
typedef struct IRag IRag;
typedef struct {
  const float* vertices; /* 9 floats each: position, normal, colour */
  int vertexCount, shadowStart, viewStart;
  float viewProj[16];
} IRagFrame;

IRag* irag_create(void);
void irag_destroy(IRag*);
void irag_advance(IRag*, float dt);
void irag_move(IRag*, float right, float forward);
void irag_look(IRag*, float yaw, float pitch);
void irag_use(IRag*);
void irag_grab(IRag*);
void irag_select(IRag*, int slot);
void irag_reset(IRag*);
void irag_toggle_motor(IRag*);
void irag_cycle_view(IRag*); /* skin, muscle, skeleton */
int irag_motor_on(const IRag*);
IRagFrame irag_frame(IRag*, float aspect);
int irag_slot(const IRag*);
int irag_holding(const IRag*);
const char* irag_hud(IRag*);
#ifdef __cplusplus
}
#endif
#endif

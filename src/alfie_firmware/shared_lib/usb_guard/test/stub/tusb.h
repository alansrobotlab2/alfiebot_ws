#pragma once
extern bool g_mounted, g_suspended; extern int g_connects, g_disconnects; extern bool g_pullup;
inline bool tud_mounted(){ return g_mounted; } inline bool tud_suspended(){ return g_suspended; }
inline bool tud_connect(){ g_connects++; g_pullup=true; return true; }
inline bool tud_disconnect(){ g_disconnects++; g_pullup=false; return true; }

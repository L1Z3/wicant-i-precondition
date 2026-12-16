// host-test stub for the cJSON surface used by the config and remote-command
// handlers. tests provide the implementations they link against.
#pragma once

#include <stddef.h>

typedef struct cJSON {
	char *valuestring;
} cJSON;

cJSON *cJSON_CreateObject(void);
void cJSON_AddStringToObject(cJSON *item, const char *name, const char *value);
void cJSON_AddNumberToObject(cJSON *item, const char *name, double number);
void cJSON_AddBoolToObject(cJSON *item, const char *name, int boolean);
cJSON *cJSON_CreateString(const char *string);
char *cJSON_PrintUnformatted(const cJSON *item);
char *cJSON_Print(const cJSON *item);
void cJSON_Delete(cJSON *item);
cJSON *cJSON_Parse(const char *value);
cJSON *cJSON_ParseWithLength(const char *value, size_t buffer_length);
cJSON *cJSON_GetObjectItem(const cJSON *object, const char *string);
int cJSON_IsString(const cJSON *item);
int cJSON_IsBool(const cJSON *item);
int cJSON_IsTrue(const cJSON *item);
int cJSON_ReplaceItemInObject(cJSON *object, const char *string, cJSON *newitem);
int cJSON_SetValuestring(cJSON *object, const char *valuestring);

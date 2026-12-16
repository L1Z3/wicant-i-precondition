// host-test stub for the small cJSON surface used by the remote-command
// refusal path. tests provide the implementations.
#pragma once

typedef struct cJSON {
	char *valuestring;
} cJSON;

cJSON *cJSON_CreateObject(void);
void cJSON_AddStringToObject(cJSON *item, const char *name, const char *value);
char *cJSON_PrintUnformatted(const cJSON *item);
void cJSON_Delete(cJSON *item);
cJSON *cJSON_Parse(const char *value);
cJSON *cJSON_GetObjectItem(const cJSON *object, const char *string);
int cJSON_IsString(const cJSON *item);

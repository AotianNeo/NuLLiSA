#pragma once
#include "bm_power.h"
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>

static inline PowerSupply mock_supply(const char *spec) {
    PowerSupply s = {.present=3,.voltage=11400,.design=52000,.full=50000};
    unsigned cap=72;
    char buf[256], *save=NULL;
    snprintf(buf,sizeof buf,"%s",spec);
    for (char *k=strtok_r(buf,",",&save); k; k=strtok_r(NULL,",",&save)) {
        char *p=strchr(k,'=');
        if (!p) continue;
        *p++=0;
        unsigned v=strtoul(p,NULL,10);
        if (!strcmp(k,"ac")) s.online=!!v;
        else if (!strcmp(k,"cap")) cap=v>100?100:v;
        else if (!strcmp(k,"state")) s.state=v&7;
        else if (!strcmp(k,"rate")) s.rate=v;
        else if (!strcmp(k,"volt")) s.voltage=v;
        else if (!strcmp(k,"full")) s.full=v;
        else if (!strcmp(k,"design")) s.design=v;
        else if (!strcmp(k,"dvolt")) s.design_voltage=v;
    }
    if (!s.design_voltage) s.design_voltage=s.voltage;
    s.remaining=(uint64_t)s.full*cap/100;
    return s;
}

static inline unsigned supply_milli(const char *dir, const char *key) {
    unsigned long long val=0;
    char path[512];
    snprintf(path,sizeof path,"%s/%s",dir,key);
    FILE *fp=fopen(path,"r");
    if (!fp) return UINT32_MAX;
    int ok=fscanf(fp,"%llu",&val);
    fclose(fp);
    return ok==1 ? val/1000 : UINT32_MAX;
}

static inline uint32_t supply_energy(const char *dir, const char *energy,
                                     const char *charge, unsigned mv) {
    unsigned value=supply_milli(dir,energy);
    if (value!=UINT32_MAX) return value;
    unsigned mah=supply_milli(dir,charge);
    return mah==UINT32_MAX || mv==UINT32_MAX ? UINT32_MAX : (uint64_t)mah*mv/1000;
}

static inline PowerSupply linux_supply(const char *root) {
    const char *spec=getenv("CHIMERA_BATT_MOCK");
    if (spec) return mock_supply(spec);
    PowerSupply s={0};
    DIR *d=opendir(root);
    struct dirent *entry;
    while (d && (entry=readdir(d))) {
        if (entry->d_name[0]=='.') continue;
        char dir[384], path[512], line[256];
        snprintf(dir,sizeof dir,"%s/%s",root,entry->d_name);
        snprintf(path,sizeof path,"%s/uevent",dir);
        FILE *fp=fopen(path,"r");
        if (!fp) continue;
        bool battery=false, present=true, peripheral=false;
        int online=-1, cap=-1;
        unsigned state=0;
        while (fgets(line,sizeof line,fp)) {
            line[strcspn(line,"\n")]=0;
            if (!strcmp(line,"POWER_SUPPLY_TYPE=Battery")) battery=true;
            if (!strcmp(line,"POWER_SUPPLY_SCOPE=Device")) peripheral=true;
            if (!strcmp(line,"POWER_SUPPLY_PRESENT=0")) present=false;
            if (!strcmp(line,"POWER_SUPPLY_STATUS=Discharging")) state|=1;
            if (!strcmp(line,"POWER_SUPPLY_STATUS=Charging")) state|=2;
            if (!strcmp(line,"POWER_SUPPLY_CAPACITY_LEVEL=Critical")) state|=4;
            sscanf(line,"POWER_SUPPLY_ONLINE=%d",&online);
            sscanf(line,"POWER_SUPPLY_CAPACITY=%d",&cap);
        }
        fclose(fp);
        if (peripheral || !present) continue;
        if (!battery && online>=0) {
            s.present|=1;
            s.online|=!!online;
        }
        if (!battery || (s.present&2)) continue;
        s.present|=2;
        s.state=state;
        s.voltage=supply_milli(dir,"voltage_now");
        unsigned mv=supply_milli(dir,"voltage_min_design");
        if (mv==UINT32_MAX) mv=s.voltage;
        s.design_voltage=mv;
        s.rate=supply_energy(dir,"power_now","current_now",s.voltage);
        s.design=supply_energy(dir,"energy_full_design","charge_full_design",mv);
        s.full=supply_energy(dir,"energy_full","charge_full",mv);
        s.remaining=supply_energy(dir,"energy_now","charge_now",mv);
        if (s.remaining==UINT32_MAX && cap>=0 && cap<=100 && s.full!=UINT32_MAX)
            s.remaining=(uint64_t)s.full*cap/100;
    }
    if (d) closedir(d);
    if (!(s.present&1)) s.online=!(s.state&1);
    return s;
}

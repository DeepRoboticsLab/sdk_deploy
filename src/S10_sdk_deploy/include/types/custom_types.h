#pragma once
#include <limits.h>
#include <unistd.h>

#include "common_types.h"

namespace types{
    inline std::string GetAbsPath(){
        char buffer[PATH_MAX];
        if(getcwd(buffer, sizeof(buffer)) != NULL){
            return std::string(buffer);
        }
        return "";
    }
};

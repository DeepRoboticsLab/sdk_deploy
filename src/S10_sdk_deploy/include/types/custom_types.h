#pragma once

#include "common_types.h"

namespace types{
    

    

    

    

    
    
    enum KeyCode {
        L1,
        L2,
        R1,
        R2,
        UNKNOWN
    };

    inline std::string GetAbsPath(){
        char buffer[PATH_MAX];
        if(getcwd(buffer, sizeof(buffer)) != NULL){
            return std::string(buffer);
        }
        return "";
    }
};

//
// Created by hmetc on 15.07.24.
//

#ifndef ADP_GUI_COMMUNICATIONSTRUCTDEFINITION_H
#define ADP_GUI_COMMUNICATIONSTRUCTDEFINITION_H
#include <string>


struct bagData_t{
    std::vector<std::string> topics;
    std::string path;
    bool mcap;
    bool hdf;
    std::vector<std::string> can;
};

#endif //ADP_GUI_COMMUNICATIONSTRUCTDEFINITION_H

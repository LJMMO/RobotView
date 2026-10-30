#ifndef _ROBOTAPPLICATIONSERVICES_EXPORT_H_

#define _ROBOTAPPLICATIONSERVICES_EXPORT_H_



// ApplicationServices 与 Backend 等同名头文件会优先命中本路径；转发到 Backend 的集中导出表，

// 避免 ROBOTBACKEND_API / ROBOTKINEMATICS_API 等宏在消费其它 DLL 头文件时未定义。

#include "../../RobotBackend/inc/RobotExport.h"



#endif


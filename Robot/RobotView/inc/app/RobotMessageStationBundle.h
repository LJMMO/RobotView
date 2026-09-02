#ifndef _ROBOTVIEW_MESSAGE_STATION_BUNDLE_H_

#define _ROBOTVIEW_MESSAGE_STATION_BUNDLE_H_



#include <QString>

#include <memory>



class RobotDocumentContext;



class RobotMessageStationBundle

{

public:

    RobotMessageStationBundle();

    ~RobotMessageStationBundle();



    RobotMessageStationBundle(const RobotMessageStationBundle&) = delete;

    RobotMessageStationBundle& operator=(const RobotMessageStationBundle&) = delete;



    void setupTransport(const RobotDocumentContext& context, const QString& documentId);

    void setupStation(const RobotDocumentContext& context);



private:

    struct Impl;

    std::unique_ptr<Impl> impl_;

};



void wireDocumentStation(RobotDocumentContext& context, RobotMessageStationBundle& bundle);



#endif // _ROBOTVIEW_MESSAGE_STATION_BUNDLE_H_


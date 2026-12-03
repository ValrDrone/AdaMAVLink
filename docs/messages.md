# Messages

Generated from `definitions/adamavlink.xml` by
`generator/adamavlink_gen.py` (`make generate`); the selection is
`generator/messages.txt`.

| Message | ID | Package | Payload bytes | CRC_EXTRA |
| --- | --- | --- | --- | --- |
| HEARTBEAT | 0 | `MAVLink.Messages.Heartbeat` | 9 | 50 |
| SYS_STATUS | 1 | `MAVLink.Messages.Sys_Status` | 43 | 124 |
| PARAM_REQUEST_READ | 20 | `MAVLink.Messages.Param_Request_Read` | 20 | 214 |
| PARAM_REQUEST_LIST | 21 | `MAVLink.Messages.Param_Request_List` | 2 | 159 |
| PARAM_VALUE | 22 | `MAVLink.Messages.Param_Value` | 25 | 220 |
| PARAM_SET | 23 | `MAVLink.Messages.Param_Set` | 23 | 168 |
| GPS_RAW_INT | 24 | `MAVLink.Messages.Gps_Raw_Int` | 52 | 24 |
| ATTITUDE | 30 | `MAVLink.Messages.Attitude` | 28 | 39 |
| GLOBAL_POSITION_INT | 33 | `MAVLink.Messages.Global_Position_Int` | 28 | 104 |
| MISSION_CURRENT | 42 | `MAVLink.Messages.Mission_Current` | 6 | 28 |
| MISSION_REQUEST_LIST | 43 | `MAVLink.Messages.Mission_Request_List` | 3 | 132 |
| MISSION_COUNT | 44 | `MAVLink.Messages.Mission_Count` | 5 | 221 |
| MISSION_CLEAR_ALL | 45 | `MAVLink.Messages.Mission_Clear_All` | 3 | 232 |
| MISSION_ITEM_REACHED | 46 | `MAVLink.Messages.Mission_Item_Reached` | 2 | 11 |
| MISSION_ACK | 47 | `MAVLink.Messages.Mission_Ack` | 4 | 153 |
| MISSION_REQUEST_INT | 51 | `MAVLink.Messages.Mission_Request_Int` | 5 | 196 |
| MISSION_ITEM_INT | 73 | `MAVLink.Messages.Mission_Item_Int` | 38 | 38 |
| COMMAND_INT | 75 | `MAVLink.Messages.Command_Int` | 35 | 158 |
| COMMAND_LONG | 76 | `MAVLink.Messages.Command_Long` | 33 | 152 |
| COMMAND_ACK | 77 | `MAVLink.Messages.Command_Ack` | 10 | 143 |
| RADIO_STATUS | 109 | `MAVLink.Messages.Radio_Status` | 9 | 185 |
| FILE_TRANSFER_PROTOCOL | 110 | `MAVLink.Messages.File_Transfer_Protocol` | 254 | 84 |
| LOG_REQUEST_LIST | 117 | `MAVLink.Messages.Log_Request_List` | 6 | 128 |
| LOG_ENTRY | 118 | `MAVLink.Messages.Log_Entry` | 14 | 56 |
| LOG_REQUEST_DATA | 119 | `MAVLink.Messages.Log_Request_Data` | 12 | 116 |
| LOG_DATA | 120 | `MAVLink.Messages.Log_Data` | 97 | 134 |
| LOG_ERASE | 121 | `MAVLink.Messages.Log_Erase` | 2 | 237 |
| LOG_REQUEST_END | 122 | `MAVLink.Messages.Log_Request_End` | 2 | 203 |
| AUTOPILOT_VERSION | 148 | `MAVLink.Messages.Autopilot_Version` | 78 | 178 |
| HOME_POSITION | 242 | `MAVLink.Messages.Home_Position` | 60 | 104 |
| STATUSTEXT | 253 | `MAVLink.Messages.Statustext` | 54 | 83 |
| COMPONENT_METADATA | 397 | `MAVLink.Messages.Component_Metadata` | 108 | 182 |

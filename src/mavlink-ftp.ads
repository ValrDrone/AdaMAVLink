pragma SPARK_Mode (On);

with MAVLink.Messages.File_Transfer_Protocol;

--  The payload of FILE_TRANSFER_PROTOCOL as MAVLink FTP v1 lays it out
--  (https://mavlink.io/en/services/ftp.html), little-endian:
--
--     0 .. 1   seq_number      a response carries its request's
--     2        session
--     3        opcode
--     4        size            bytes of data used
--     5        req_opcode      the request an ACK or NAK answers
--     6        burst_complete  1 on a burst's last message
--     7        padding
--     8 .. 11  offset
--    12 ..     data            at most Max_Data bytes
--
--  Only the layout: what a server or client does with it is theirs.
package MAVLink.FTP is
   Max_Data : constant := 239;

   subtype Data_Bytes is Byte_Array (1 .. Max_Data);

   --  Opcodes (MAV_FTP_OPCODE).
   None_Op           : constant Unsigned_8 := 0;
   Terminate_Session : constant Unsigned_8 := 1;
   Reset_Sessions    : constant Unsigned_8 := 2;
   List_Directory    : constant Unsigned_8 := 3;
   Open_File_RO      : constant Unsigned_8 := 4;
   Read_File         : constant Unsigned_8 := 5;
   Calc_File_CRC32   : constant Unsigned_8 := 14;
   Burst_Read_File   : constant Unsigned_8 := 15;
   Ack               : constant Unsigned_8 := 128;
   Nak               : constant Unsigned_8 := 129;

   --  NAK error codes (MAV_FTP_ERR), in data (1).
   Fail                  : constant Unsigned_8 := 1;
   Fail_Errno            : constant Unsigned_8 := 2;
   Invalid_Data_Size     : constant Unsigned_8 := 3;
   Invalid_Session       : constant Unsigned_8 := 4;
   No_Sessions_Available : constant Unsigned_8 := 5;
   End_Of_File           : constant Unsigned_8 := 6;
   Unknown_Command       : constant Unsigned_8 := 7;
   File_Exists           : constant Unsigned_8 := 8;
   File_Protected        : constant Unsigned_8 := 9;
   File_Not_Found        : constant Unsigned_8 := 10;

   type Packet is record
      Seq            : Unsigned_16 := 0;
      Session        : Unsigned_8 := 0;
      Opcode         : Unsigned_8 := 0;
      Size           : Unsigned_8 := 0;
      Req_Opcode     : Unsigned_8 := 0;
      Burst_Complete : Unsigned_8 := 0;
      Offset         : Unsigned_32 := 0;
      Data           : Data_Bytes := [others => 0];
   end record;

   subtype Payload is MAVLink.Messages.File_Transfer_Protocol.Payload_Array;

   function To_Payload (P : Packet) return Payload;

   --  The padding byte is not kept.
   function From_Payload (B : Payload) return Packet;

   --  The bytes of data a packet carries as text, the first Size of them
   --  (at most Max_Data), up to the first NUL: a path in OpenFileRO.
   function Text (P : Packet) return String
   with Post => Text'Result'First = 1 and then Text'Result'Length <= Max_Data;
end MAVLink.FTP;

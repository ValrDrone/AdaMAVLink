with Ada.Text_IO;
with MAVLink;     use MAVLink;
with MAVLink.FTP; use MAVLink.FTP;

--  The FTP payload's layout: the header as pymavlink's mavftp packs it
--  (struct "<HBBBBBBI", then the data), a round trip, and paths as text.
procedure Test_FTP is
   procedure Check (Condition : Boolean; Message : String) is
   begin
      if not Condition then
         raise Program_Error with Message;
      end if;
   end Check;

   P : Packet;
   B : Payload;
begin
   P := (Seq => 16#1234#, Session => 1, Opcode => Read_File, Size => 3,
         Req_Opcode => Open_File_RO, Burst_Complete => 1, Offset => 16#0102_0304#,
         Data => [1 => 16#41#, 2 => 16#42#, 3 => 16#43#, others => 0]);
   B := To_Payload (P);
   Check (B (1 .. 16) = [16#34#, 16#12#, 1, 5, 3, 4, 1, 0, 16#04#, 16#03#, 16#02#, 16#01#,
                         16#41#, 16#42#, 16#43#, 0],
          "header and data at their offsets");
   Check (B'Length = 251, "the whole payload");
   Check (From_Payload (B) = P, "a payload reads back as the packet");
   B (8) := 7;
   Check (From_Payload (B) = P, "padding is ignored");

   P.Data := [others => 0];
   P.Data (1 .. 10) := [Character'Pos ('p'), Character'Pos ('a'), Character'Pos ('r'),
                        Character'Pos ('a'), Character'Pos ('m'), Character'Pos ('.'),
                        Character'Pos ('j'), Character'Pos ('s'), Character'Pos ('o'),
                        Character'Pos ('n')];
   P.Size := 10;
   Check (Text (P) = "param.json", "a path as text");
   P.Size := 5;
   Check (Text (P) = "param", "only Size bytes");
   P.Size := 12;
   Check (Text (P) = "param.json", "up to a NUL");
   P.Size := 255;
   Check (Text (P) = "param.json", "a size past the data stops at the data");
   Ada.Text_IO.Put_Line ("FTP payload checks passed");
end Test_FTP;

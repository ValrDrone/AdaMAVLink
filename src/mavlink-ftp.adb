pragma SPARK_Mode (On);

package body MAVLink.FTP is
   Data_At : constant := 13;  --  data (1) in the 1-based payload

   function To_Payload (P : Packet) return Payload is
      B : Payload := [others => 0];
   begin
      B (1) := Unsigned_8 (P.Seq and 255);
      B (2) := Unsigned_8 (Shift_Right (P.Seq, 8));
      B (3) := P.Session;
      B (4) := P.Opcode;
      B (5) := P.Size;
      B (6) := P.Req_Opcode;
      B (7) := P.Burst_Complete;
      B (8) := 0;
      for K in 0 .. 3 loop
         B (9 + K) := Unsigned_8 (Shift_Right (P.Offset, 8 * K) and 255);
      end loop;
      B (Data_At .. B'Last) := P.Data;
      return B;
   end To_Payload;

   function From_Payload (B : Payload) return Packet is
      P : constant Packet :=
        (Seq            => Unsigned_16 (B (1)) or Shift_Left (Unsigned_16 (B (2)), 8),
         Session        => B (3),
         Opcode         => B (4),
         Size           => B (5),
         Req_Opcode     => B (6),
         Burst_Complete => B (7),
         Offset         =>
           Unsigned_32 (B (9))
           or Shift_Left (Unsigned_32 (B (10)), 8)
           or Shift_Left (Unsigned_32 (B (11)), 16)
           or Shift_Left (Unsigned_32 (B (12)), 24),
         Data           => B (Data_At .. B'Last));
   begin
      return P;
   end From_Payload;

   --  The first Size bytes of data (at most Max_Data), up to the first NUL.
   function Text_Length (P : Packet) return Natural
   with Post => Text_Length'Result <= Max_Data
   is
      Limit : constant Natural := Natural'Min (Natural (P.Size), Max_Data);
   begin
      for K in 1 .. Limit loop
         if P.Data (K) = 0 then
            return K - 1;
         end if;
      end loop;
      return Limit;
   end Text_Length;

   function Text (P : Packet) return String is
      S : String (1 .. Text_Length (P));
   begin
      for K in S'Range loop
         S (K) := Character'Val (P.Data (K));
      end loop;
      return S;
   end Text;
end MAVLink.FTP;

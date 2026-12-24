; KINETIC setup program (Inno Setup 6.4 or newer).
;
; Do not compile this file by hand: tools\build-installer.ps1 checks the
; package, writes defines.iss, patches.iss, files.txt, the licence texts and the
; pictures next to a copy of this file, and compiles that copy.

#if Ver < EncodeVer(6, 4, 0)
  #error KINETIC needs Inno Setup 6.4 or newer
#endif
; Version, VersionNumbers, Channel, Title, DefaultFolder, Package, OutDir, OutName, SourceUrl
#include "defines.iss"

[Setup]
; One AppId per channel (GetAppId). A version installed beside another one has
; its own, so it has its own uninstall entry.
AppId={code:GetAppId}
AppName=KINETIC
AppVersion={#Version}
AppVerName=KINETIC {#Version}
AppPublisher=KINETIC
#if SourceUrl != ""
AppPublisherURL={#SourceUrl}
AppSupportURL={#SourceUrl}
AppUpdatesURL={#SourceUrl}/releases
#endif
VersionInfoVersion={#VersionNumbers}
VersionInfoDescription=KINETIC {#Version} Setup
VersionInfoProductTextVersion={#Version}
; Per user, no administrator rights: the game keeps its saves beside the program.
PrivilegesRequired=lowest
DefaultDirName={localappdata}\Programs\{#DefaultFolder}
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
; The code below finds the installed version itself. An AppId made by code
; needs UsePreviousLanguage=no.
UsePreviousAppDir=no
UsePreviousGroup=no
UsePreviousLanguage=no
UsePreviousSetupType=no
UsePreviousTasks=no
DisableWelcomePage=no
DisableDirPage=no
DisableProgramGroupPage=yes
DisableReadyPage=no
DirExistsWarning=no
; Never offer to end a running game: the code refuses instead.
CloseApplications=no
RestartApplications=no
SetupMutex=KINETIC-setup-{#Channel}
SetupLogging=yes
ShowLanguageDialog=auto
Compression=lzma2/max
SolidCompression=yes
OutputDir={#OutDir}
OutputBaseFilename={#OutName}
WizardStyle=modern
WizardImageFile=art\side-164.bmp,art\side-202.bmp,art\side-240.bmp,art\side-315.bmp,art\side-403.bmp,art\side-534.bmp
WizardSmallImageFile=art\small-58.bmp,art\small-77.bmp,art\small-97.bmp,art\small-124.bmp,art\small-159.bmp
SetupIconFile=art\kinetic.ico
UninstallDisplayIcon={app}\setup\kinetic.ico
UninstallDisplayName=KINETIC {#Version}

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"; InfoBeforeFile: "licence-en.txt"
Name: "spanish"; MessagesFile: "compiler:Languages\Spanish.isl"; InfoBeforeFile: "licence-es.txt"

#include "text-en.iss"
#include "text-es.iss"

[Files]
Source: "{#Package}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs
; What this version puts in the folder: the next one removes what it no longer ships.
Source: "files.txt"; DestDir: "{app}\setup"; Flags: ignoreversion
Source: "art\kinetic.ico"; DestDir: "{app}\setup"; Flags: ignoreversion

[Icons]
Name: "{userdesktop}\{code:GetTitle}"; Filename: "{app}\KINETIC.cmd"; WorkingDir: "{app}"; IconFilename: "{app}\setup\kinetic.ico"; Check: WantDesktop
Name: "{userprograms}\{code:GetTitle}\KINETIC"; Filename: "{app}\KINETIC.cmd"; WorkingDir: "{app}"; IconFilename: "{app}\setup\kinetic.ico"; Check: WantStartMenu
Name: "{userprograms}\{code:GetTitle}\{cm:ScArena}"; Filename: "{app}\KINETIC-Arena.cmd"; WorkingDir: "{app}"; IconFilename: "{app}\setup\kinetic.ico"; Check: WantStartMenu
Name: "{userprograms}\{code:GetTitle}\{cm:ScReadme}"; Filename: "{app}\README.txt"; Check: WantStartMenu
Name: "{userprograms}\{code:GetTitle}\{cm:ScUninstall}"; Filename: "{uninstallexe}"; Check: WantStartMenu

[Run]
Filename: "{app}\KINETIC.cmd"; WorkingDir: "{app}"; Description: "{cm:PlayNow}"; Flags: postinstall unchecked nowait skipifsilent shellexec

[Code]
const
  UninstallKey = 'Software\Microsoft\Windows\CurrentVersion\Uninstall\';
  StableCamera = 'OPENMW_RAGDOLL_K2_STABLE_CAMERA';
  PatchesBegin = '# >>> KINETIC mod patches (written by Setup)';
  PatchesEnd = '# <<< KINETIC mod patches';
  // The player's own files and folders, as in tools\package-kinetic.ps1 ($kept).
  // An update never touches them; the uninstaller asks.
  PersonalNames = 'config|userdata|morrowind-data.txt|kinetic-switches.cfg|kinetic-tuning.cfg|kinetic_combat.cfg|mods.cfg|mods.cfg.bak|fight-start.txt';

var
  InstalledPage, OptionsPage: TWizardPage;
  MorrowindPage: TInputDirWizardPage;
  PatchesPage: TInputOptionWizardPage;
  KeepCheck, CameraCheck, ModsCheck, DesktopCheck, StartMenuCheck: TNewCheckBox;
  MorrowindNote, ModsNote: TNewStaticText;
  // The installed version of this channel ('' = none).
  PrevDir, PrevVersion: String;
  // The folder the Morrowind and options pages were last filled for.
  PreparedDir: String;
  PatchIds, PatchNames, PatchContents: TArrayOfString;
  OldFiles: TArrayOfString;
  KeepPersonal: Boolean;

// ---------------------------------------------------------------------------
// Small helpers

// Cuts the text before the first Sep off S and returns it. Never assign the
// result to S itself.
function TakePart(var S: String; const Sep: String): String;
var
  P: Integer;
begin
  P := Pos(Sep, S);
  if P = 0 then
  begin
    Result := S;
    S := '';
  end
  else
  begin
    Result := Copy(S, 1, P - 1);
    Delete(S, 1, P + Length(Sep) - 1);
  end;
end;

// Compares dotted lists: numbers as numbers, anything else as text.
function CompareParts(const A, B: String): Integer;
var
  RestA, RestB, PartA, PartB: String;
  NumberA, NumberB: Integer;
begin
  Result := 0;
  RestA := A;
  RestB := B;
  while (Result = 0) and ((RestA <> '') or (RestB <> '')) do
  begin
    PartA := TakePart(RestA, '.');
    PartB := TakePart(RestB, '.');
    NumberA := StrToIntDef(PartA, -1);
    NumberB := StrToIntDef(PartB, -1);
    if (NumberA >= 0) and (NumberB >= 0) then
      Result := NumberA - NumberB
    else
      Result := CompareText(PartA, PartB);
  end;
end;

// 1.0.0-beta.1 < 1.0.0-beta.2 < 1.0.0 < 1.0.1
function CompareVersions(const A, B: String): Integer;
var
  LabelA, LabelB, CoreA, CoreB: String;
begin
  LabelA := A;
  LabelB := B;
  CoreA := TakePart(LabelA, '-');
  CoreB := TakePart(LabelB, '-');
  Result := CompareParts(CoreA, CoreB);
  if Result <> 0 then
    Exit;
  if (LabelA = '') and (LabelB <> '') then
    Result := 1
  else if (LabelA <> '') and (LabelB = '') then
    Result := -1
  else
    Result := CompareParts(LabelA, LabelB);
end;

function IsPersonal(const FirstName: String): Boolean;
var
  Names, Name: String;
begin
  Result := False;
  Names := PersonalNames;
  while (Names <> '') and not Result do
  begin
    Name := TakePart(Names, '|');
    Result := CompareText(Name, FirstName) = 0;
  end;
end;

// True if the whole text fits Windows' own (ANSI) code page: the game cannot
// open a path that does not.
function IsPlain(const S: String): Boolean;
var
  Narrow: AnsiString;
begin
  Narrow := AnsiString(S);
  Result := String(Narrow) = S;
end;

// The bytes a .cmd file reads S from: the launcher's "set /p" and "for /f"
// decode with the console's (OEM) code page. False if S has letters it lacks.
function OemBytes(const S: String; var Bytes: AnsiString): Boolean;
var
  Trial: AnsiString;
begin
  Result := False;
  if (S = '') or not IsPlain(S) then
    Exit;
  Trial := AnsiString(S);
  CharToOemBuff(Trial);
  OemToCharBuff(Trial);
  if String(Trial) <> S then
    Exit;
  Bytes := AnsiString(S);
  CharToOemBuff(Bytes);
  Result := True;
end;

// The same for a folder. One with other letters goes by its short (8.3) name.
function FolderBytes(const Dir: String; var Bytes: AnsiString): Boolean;
begin
  Result := OemBytes(Dir, Bytes);
  if not Result then
    Result := OemBytes(GetShortName(Dir), Bytes);
end;

// A running program's file cannot be opened for writing. Nothing is written.
function ExeInUse(const Dir: String): Boolean;
var
  Stream: TFileStream;
begin
  Result := False;
  if not FileExists(AddBackslash(Dir) + 'openmw.exe') then
    Exit;
  try
    // $0042 = fmOpenReadWrite or fmShareDenyNone
    Stream := TFileStream.Create(AddBackslash(Dir) + 'openmw.exe', $0042);
    Stream.Free;
  except
    Result := True;
  end;
end;

procedure Problem(const Name, Detail: String);
begin
  SuppressibleMsgBox(FmtMessage(CustomMessage(Name), [Detail]), mbError, MB_OK, IDOK);
end;

// Asks the player to close the game. Setup never ends it.
function NotRunning(const Dir: String): Boolean;
begin
  Result := not ExeInUse(Dir);
  while not Result do
  begin
    if SuppressibleMsgBox(FmtMessage(CustomMessage('Running'), [Dir]), mbError, MB_RETRYCANCEL, IDCANCEL) <> IDRETRY then
      Exit;
    Result := not ExeInUse(Dir);
  end;
end;

procedure AddLine(var Lines: TArrayOfString; const Line: String);
var
  Count: Integer;
begin
  Count := GetArrayLength(Lines);
  SetArrayLength(Lines, Count + 1);
  Lines[Count] := Line;
end;

procedure SaveLines(const FileName: String; const Lines: TArrayOfString);
begin
  // Without a byte order mark: the engine would read it as part of the first name.
  if not SaveStringsToUTF8FileWithoutBOM(FileName, Lines, False) then
    Problem('CannotWrite', FileName);
end;

// ---------------------------------------------------------------------------
// The installed version and this one

procedure FindInstalled;
var
  Key, Dir: String;
begin
  PrevDir := '';
  PrevVersion := '';
  Key := UninstallKey + 'KINETIC-{#Channel}_is1';
  if not RegQueryStringValue(HKCU, Key, 'Inno Setup: App Path', Dir) then
    Exit;
  if not FileExists(AddBackslash(Dir) + 'openmw.exe') then
    Exit;
  PrevDir := RemoveBackslashUnlessRoot(Dir);
  if not RegQueryStringValue(HKCU, Key, 'DisplayVersion', PrevVersion) then
    PrevVersion := '?';
end;

// "Keep the installed version too" is ticked.
function SideBySide: Boolean;
begin
  Result := False;
  // Setup asks for the AppId before the wizard's pages exist.
  if Assigned(KeepCheck) then
    Result := (PrevDir <> '') and KeepCheck.Checked;
end;

function GetAppId(Param: String): String;
begin
  if SideBySide then
    Result := 'KINETIC-{#Version}'
  else
    Result := 'KINETIC-{#Channel}';
end;

// The name of the shortcuts.
function GetTitle(Param: String): String;
begin
  if SideBySide then
    Result := 'KINETIC {#Version}'
  else
    Result := '{#Title}';
end;

function TargetDir: String;
begin
  Result := RemoveBackslashUnlessRoot(WizardDirValue);
end;

// The AppId of the KINETIC installation in a folder ('' = none).
function OwnerOf(const Dir: String): String;
begin
  Result := GetIniString('KINETIC', 'AppId', '', AddBackslash(Dir) + 'setup\install.ini');
end;

function IsInside(const Dir, Parent: String): Boolean;
begin
  Result := Pos(AnsiUpperCase(AddBackslash(Parent)), AnsiUpperCase(AddBackslash(Dir))) = 1;
end;

function CheckDir(const Dir: String): Boolean;
begin
  Result := False;
  if IsInside(Dir, ExpandConstant('{commonpf32}')) or IsInside(Dir, ExpandConstant('{commonpf64}')) then
    Problem('DirProgramFiles', Dir)
  else if not IsPlain(Dir) then
    Problem('DirBadPath', Dir)
  else if (OwnerOf(Dir) <> '') and (OwnerOf(Dir) <> GetAppId('')) then
    Problem('DirOwned', Dir)
  else if FileExists(AddBackslash(Dir) + 'openmw.exe') and not FileExists(AddBackslash(Dir) + 'KINETIC.cmd') then
    Problem('DirOther', Dir)
  else
    Result := NotRunning(Dir);
end;

// ---------------------------------------------------------------------------
// Finding Morrowind

function IsMorrowind(const Dir: String): Boolean;
begin
  Result := False;
  if Dir <> '' then
    Result := FileExists(AddBackslash(Dir) + 'Morrowind.esm');
end;

// Accepts the game's own folder too, and returns its "Data Files".
function TidyMorrowind(const Dir: String): String;
var
  Tidy: String;
begin
  Tidy := RemoveBackslashUnlessRoot(Trim(RemoveQuotes(Trim(Dir))));
  if (Tidy <> '') and not IsMorrowind(Tidy) then
    if IsMorrowind(AddBackslash(Tidy) + 'Data Files') then
      Tidy := AddBackslash(Tidy) + 'Data Files';
  Result := Tidy;
end;

// Keeps the first folder that holds the game.
procedure TryMorrowind(var Found: String; const Dir, Source: String);
var
  Candidate: String;
begin
  if (Found <> '') or (Trim(Dir) = '') then
    Exit;
  Candidate := TidyMorrowind(Dir);
  if IsMorrowind(Candidate) then
  begin
    Found := Candidate;
    Log('Morrowind found by ' + Source + ': ' + Candidate);
  end;
end;

// morrowind-data.txt of a KINETIC folder (one line, OEM code page).
procedure TryKineticFolder(var Found: String; const Dir: String);
var
  Bytes: AnsiString;
  Line, Rest: String;
begin
  if (Found <> '') or (Dir = '') then
    Exit;
  if not FileExists(AddBackslash(Dir) + 'morrowind-data.txt') then
    Exit;
  if not LoadStringFromFile(AddBackslash(Dir) + 'morrowind-data.txt', Bytes) then
    Exit;
  OemToCharBuff(Bytes);
  Rest := String(Bytes);
  Line := TakePart(Rest, #10);
  TryMorrowind(Found, Line, 'a KINETIC folder');
end;

// Steam's libraryfolders.vdf: "path" "D:\\Games\\Steam" (older: "1" "D:\\Games").
procedure TrySteam(var Found: String; const SteamDir: String);
var
  Steam, Line, Rest, Folder: String;
  Lines: TArrayOfString;
  I, P: Integer;
begin
  if (Found <> '') or (SteamDir = '') then
    Exit;
  Steam := SteamDir;
  StringChangeEx(Steam, '/', '\', True);
  Steam := AddBackslash(Steam);
  TryMorrowind(Found, Steam + 'steamapps\common\Morrowind', 'Steam');
  if not FileExists(Steam + 'steamapps\libraryfolders.vdf') then
    Exit;
  if not LoadStringsFromFile(Steam + 'steamapps\libraryfolders.vdf', Lines) then
    Exit;
  for I := 0 to GetArrayLength(Lines) - 1 do
  begin
    Line := Lines[I];
    // The quoted path of the line, from its drive letter to the closing quote.
    P := Pos(':\\', Line);
    if P > 1 then
    begin
      Rest := Copy(Line, P - 1, Length(Line));
      Folder := TakePart(Rest, '"');
      StringChangeEx(Folder, '\\', '\', True);
      TryMorrowind(Found, AddBackslash(Folder) + 'steamapps\common\Morrowind', 'a Steam library');
    end;
  end;
end;

procedure TryRegistry(var Found: String; const Key, ValueName, Source: String);
var
  Dir: String;
begin
  if Found = '' then
    if RegQueryStringValue(HKLM32, Key, ValueName, Dir) then
      TryMorrowind(Found, Dir, Source);
end;

// The data= lines of the player's own OpenMW: data="D:\Games\Data Files"
procedure TryOpenMW(var Found: String; const Config: String);
var
  Lines: TArrayOfString;
  Line, Value: String;
  I, P: Integer;
begin
  if (Found <> '') or not FileExists(Config) then
    Exit;
  if not LoadStringsFromFile(Config, Lines) then
    Exit;
  for I := 0 to GetArrayLength(Lines) - 1 do
  begin
    Line := Lines[I];
    P := Pos('=', Line);
    if P > 0 then
      if Trim(Copy(Line, 1, P - 1)) = 'data' then
      begin
        Value := Trim(Copy(Line, P + 1, Length(Line)));
        // In quotes OpenMW writes & as &&.
        StringChangeEx(Value, '&&', '&', True);
        TryMorrowind(Found, Value, 'openmw.cfg');
      end;
  end;
end;

function OpenMWConfig: String;
begin
  Result := ExpandConstant('{userdocs}') + '\My Games\OpenMW\openmw.cfg';
end;

function FindMorrowind(const Dir: String): String;
var
  Names: TArrayOfString;
  Found, Value: String;
  I: Integer;
begin
  Found := '';
  // Setup's own /MORROWIND="..." (a silent installation).
  TryMorrowind(Found, ExpandConstant('{param:MORROWIND|}'), 'the command line');
  TryKineticFolder(Found, Dir);
  TryKineticFolder(Found, PrevDir);
  // The other KINETIC installations.
  if Found = '' then
    if RegGetSubkeyNames(HKCU, 'Software\Microsoft\Windows\CurrentVersion\Uninstall', Names) then
      for I := 0 to GetArrayLength(Names) - 1 do
        if Pos('KINETIC-', Names[I]) = 1 then
          if RegQueryStringValue(HKCU, UninstallKey + Names[I], 'Inno Setup: App Path', Value) then
            TryKineticFolder(Found, Value);
  if RegQueryStringValue(HKCU, 'Software\Valve\Steam', 'SteamPath', Value) then
    TrySteam(Found, Value);
  if RegQueryStringValue(HKLM32, 'SOFTWARE\Valve\Steam', 'InstallPath', Value) then
    TrySteam(Found, Value);
  // Every GOG game: only Morrowind's folder has Morrowind.esm.
  if Found = '' then
    if RegGetSubkeyNames(HKLM32, 'SOFTWARE\GOG.com\Games', Names) then
      for I := 0 to GetArrayLength(Names) - 1 do
        TryRegistry(Found, 'SOFTWARE\GOG.com\Games\' + Names[I], 'path', 'GOG');
  TryRegistry(Found, 'SOFTWARE\Bethesda Softworks\Morrowind', 'Installed Path', 'the Bethesda registry key');
  TryOpenMW(Found, OpenMWConfig);
  Result := Found;
end;

// ---------------------------------------------------------------------------
// The player's switches (kinetic-switches.cfg beside the program)
//
// The engine reads "NAME = value" lines, skips # comments, and takes the first
// line of a name (PhysicsSystem::loadRagdollSettingsFile). kinetic-tuning.cfg,
// the in-game sliders' file, has the same lines and wins over it.

// True if this line sets the stable camera; Value is what it sets.
function IsCameraLine(const Line: String; var Value: String): Boolean;
var
  All, Setting, Name: String;
begin
  All := Line;
  // Without the comment.
  Setting := TakePart(All, '#');
  Name := TakePart(Setting, '=');
  Value := Trim(Setting);
  Result := Trim(Name) = StableCamera;
end;

function CameraValue(const FileName: String): String;
var
  Lines: TArrayOfString;
  Value: String;
  I: Integer;
begin
  Result := '';
  if not FileExists(FileName) then
    Exit;
  if not LoadStringsFromFile(FileName, Lines) then
    Exit;
  for I := 0 to GetArrayLength(Lines) - 1 do
    if IsCameraLine(Lines[I], Value) then
    begin
      Result := Value;
      Exit;
    end;
end;

function CameraIsOn(const Dir: String): Boolean;
var
  Value: String;
begin
  Value := CameraValue(AddBackslash(Dir) + 'kinetic-tuning.cfg');
  if Value = '' then
    Value := CameraValue(AddBackslash(Dir) + 'kinetic-switches.cfg');
  Result := (Value <> '') and (Value <> '0');
end;

// Sets or removes the one line; every other line stays as it is.
procedure SetCamera(const FileName: String; const TurnOn, MayAdd: Boolean);
var
  Lines, NewLines: TArrayOfString;
  Value: String;
  Written: Boolean;
  I: Integer;
begin
  SetArrayLength(NewLines, 0);
  SetArrayLength(Lines, 0);
  if FileExists(FileName) then
    if not LoadStringsFromFile(FileName, Lines) then
    begin
      Problem('CannotWrite', FileName);
      Exit;
    end;
  if (CameraValue(FileName) = '') and not (TurnOn and MayAdd) then
    Exit;
  if GetArrayLength(Lines) = 0 then
  begin
    // The engine's own heading (kineticbindings.cpp).
    AddLine(NewLines, '# KINETIC switches, written by the in-game options page.');
    AddLine(NewLines, '# Applied at the next start; an environment variable of the same name wins.');
  end;
  Written := False;
  for I := 0 to GetArrayLength(Lines) - 1 do
  begin
    if not IsCameraLine(Lines[I], Value) then
      AddLine(NewLines, Lines[I])
    else if TurnOn and not Written then
    begin
      AddLine(NewLines, StableCamera + ' = 1');
      Written := True;
    end;
  end;
  if TurnOn and not Written then
    AddLine(NewLines, StableCamera + ' = 1');
  SaveLines(FileName, NewLines);
end;

// ---------------------------------------------------------------------------
// Mod patches (mod-patches.json, through patches.iss)

procedure AddPatch(const Id, Name, Contents: String);
begin
  AddLine(PatchIds, Id);
  AddLine(PatchNames, Name);
  AddLine(PatchContents, Contents);
end;

function PatchChosen(Id: String): Boolean;
var
  I: Integer;
begin
  Result := False;
  for I := 0 to GetArrayLength(PatchIds) - 1 do
    if PatchIds[I] = Id then
      Result := PatchesPage.Values[I];
end;

// Each patch's files and text, and AddPatches with one AddPatch call for each.
#include "patches.iss"

// ---------------------------------------------------------------------------
// The pages

function AddText(const Page: TWizardPage; const Left, Top: Integer; const Text: String): TNewStaticText;
begin
  Result := TNewStaticText.Create(Page);
  Result.Parent := Page.Surface;
  Result.AutoSize := False;
  Result.WordWrap := True;
  Result.Left := Left;
  Result.Top := Top;
  Result.Width := Page.SurfaceWidth - Left;
  Result.Anchors := [akLeft, akTop, akRight];
  Result.Caption := Text;
  Result.AdjustHeight;
end;

function AddCheck(const Page: TWizardPage; const Top: Integer; const Text: String): TNewCheckBox;
begin
  Result := TNewCheckBox.Create(Page);
  Result.Parent := Page.Surface;
  Result.Left := 0;
  Result.Top := Top;
  Result.Width := Page.SurfaceWidth;
  Result.Height := ScaleY(17);
  Result.Anchors := [akLeft, akTop, akRight];
  Result.Caption := Text;
end;

// A check box with its sentence under it; Top moves to the next one.
function AddOption(var Top: Integer; const Name: String; var Note: TNewStaticText): TNewCheckBox;
begin
  Result := AddCheck(OptionsPage, Top, CustomMessage(Name));
  Note := AddText(OptionsPage, ScaleX(18), Top + ScaleY(19), CustomMessage(Name + 'Note'));
  Top := Note.Top + Note.Height + ScaleY(9);
end;

procedure MakeInstalledPage;
var
  Versions, Note: TNewStaticText;
  Order: Integer;
  Name: String;
begin
  InstalledPage := CreateCustomPage(wpInfoBefore, CustomMessage('InstalledTitle'), CustomMessage('InstalledSub'));
  Order := CompareVersions('{#Version}', PrevVersion);
  Name := 'InstalledOlder';
  if Order = 0 then
    Name := 'InstalledSame'
  else if Order < 0 then
    Name := 'InstalledNewer';
  Versions := AddText(InstalledPage, 0, 0,
    FmtMessage(CustomMessage('InstalledText'), [PrevVersion, '{#Version}', PrevDir]));
  Note := AddText(InstalledPage, 0, Versions.Top + Versions.Height + ScaleY(10), CustomMessage(Name));
  KeepCheck := AddCheck(InstalledPage, Note.Top + Note.Height + ScaleY(14), CustomMessage('KeepBoth'));
  AddText(InstalledPage, ScaleX(18), KeepCheck.Top + ScaleY(19), CustomMessage('KeepBothNote'));
  // The same version twice makes no sense.
  KeepCheck.Enabled := Order <> 0;
  KeepCheck.Checked := (Order <> 0) and (ExpandConstant('{param:KEEPOLD|0}') = '1');
end;

procedure MorrowindChanged(Sender: TObject);
var
  Dir, Tribunal, Bloodmoon: String;
begin
  Dir := TidyMorrowind(MorrowindPage.Values[0]);
  if Dir = '' then
    MorrowindNote.Caption := CustomMessage('MorrowindNone')
  else if not IsMorrowind(Dir) then
    MorrowindNote.Caption := CustomMessage('MorrowindMissing')
  else
  begin
    Tribunal := CustomMessage('NotFound');
    Bloodmoon := Tribunal;
    if FileExists(AddBackslash(Dir) + 'Tribunal.esm') then
      Tribunal := CustomMessage('Found');
    if FileExists(AddBackslash(Dir) + 'Bloodmoon.esm') then
      Bloodmoon := CustomMessage('Found');
    MorrowindNote.Caption := FmtMessage(CustomMessage('MorrowindFound'), [Tribunal, Bloodmoon]);
  end;
  MorrowindNote.AdjustHeight;
end;

procedure MakeMorrowindPage;
begin
  MorrowindPage := CreateInputDirPage(wpSelectDir, CustomMessage('MorrowindTitle'), CustomMessage('MorrowindSub'),
    CustomMessage('MorrowindText'), False, '');
  MorrowindPage.Add('');
  MorrowindNote := AddText(MorrowindPage, 0,
    MorrowindPage.Edits[0].Top + MorrowindPage.Edits[0].Height + ScaleY(14), ' ');
  MorrowindPage.Edits[0].OnChange := @MorrowindChanged;
end;

procedure MakeOptionsPage;
var
  Top: Integer;
  Note: TNewStaticText;
begin
  OptionsPage := CreateCustomPage(MorrowindPage.ID, CustomMessage('OptionsTitle'), CustomMessage('OptionsSub'));
  Top := 0;
  CameraCheck := AddOption(Top, 'Camera', Note);
  ModsCheck := AddOption(Top, 'Mods', ModsNote);
  DesktopCheck := AddOption(Top, 'Desktop', Note);
  StartMenuCheck := AddOption(Top, 'StartMenu', Note);
end;

procedure MakePatchesPage;
var
  I: Integer;
  Intro: String;
begin
  AddPatches;
  Intro := CustomMessage('PatchesNone');
  if GetArrayLength(PatchIds) > 0 then
    Intro := CustomMessage('PatchesSome');
  PatchesPage := CreateInputOptionPage(OptionsPage.ID, CustomMessage('PatchesTitle'), CustomMessage('PatchesSub'),
    Intro, False, GetArrayLength(PatchIds) > 0);
  for I := 0 to GetArrayLength(PatchIds) - 1 do
    // FmtMessage turns the message's %% back into %.
    PatchesPage.Add(PatchNames[I] + ': ' + FmtMessage(CustomMessage('Patch_' + PatchIds[I]), ['']));
end;

// Fills the Morrowind, options and patches pages for the chosen folder: from the
// files it already has, else the defaults. Once for each folder.
procedure PreparePages;
var
  Dir, Ini: String;
  I: Integer;
begin
  Dir := TargetDir;
  if CompareText(Dir, PreparedDir) = 0 then
    Exit;
  PreparedDir := Dir;
  Ini := AddBackslash(Dir) + 'setup\install.ini';
  if not IsMorrowind(TidyMorrowind(MorrowindPage.Values[0])) then
    MorrowindPage.Values[0] := FindMorrowind(Dir);
  MorrowindChanged(nil);
  CameraCheck.Checked := CameraIsOn(Dir);
  DesktopCheck.Checked := GetIniString('Options', 'Desktop', '1', Ini) <> '0';
  StartMenuCheck.Checked := GetIniString('Options', 'StartMenu', '1', Ini) <> '0';
  // The launcher asks "Load these mods with KINETIC? [Y/n]" while there is no
  // mods.cfg; here the same question has the same default.
  ModsCheck.Enabled := FileExists(OpenMWConfig) and not FileExists(AddBackslash(Dir) + 'mods.cfg');
  ModsCheck.Checked := ModsCheck.Enabled;
  if FileExists(AddBackslash(Dir) + 'mods.cfg') then
    ModsNote.Caption := CustomMessage('ModsKept')
  else if ModsCheck.Enabled then
    ModsNote.Caption := CustomMessage('ModsNote')
  else
    ModsNote.Caption := CustomMessage('ModsNone');
  for I := 0 to GetArrayLength(PatchIds) - 1 do
    PatchesPage.Values[I] := GetIniString('Patches', PatchIds[I], '0', Ini) = '1';
end;

procedure InitializeWizard;
begin
  FindInstalled;
  MakeInstalledPage;
  MakeMorrowindPage;
  MakeOptionsPage;
  MakePatchesPage;
  if PrevDir <> '' then
  begin
    // /DIR only counts for a version installed beside this one.
    if not SideBySide or (ExpandConstant('{param:DIR|}') = '') then
      WizardForm.DirEdit.Text := PrevDir;
  end
  else if ExpandConstant('{param:DIR|}') = '' then
  begin
    // Another channel lives in the usual folder: this one goes beside it.
    if (OwnerOf(TargetDir) <> '') and (OwnerOf(TargetDir) <> GetAppId('')) then
      WizardForm.DirEdit.Text := TargetDir + '-{#Channel}';
  end;
end;

function ShouldSkipPage(PageID: Integer): Boolean;
begin
  Result := False;
  if PageID = InstalledPage.ID then
    Result := PrevDir = ''
  else if PageID = wpSelectDir then
    // An update stays in its folder.
    Result := (PrevDir <> '') and not SideBySide
  else if PageID = MorrowindPage.ID then
    PreparePages;
end;

function CheckMorrowind: Boolean;
var
  Dir: String;
  Bytes: AnsiString;
begin
  Result := False;
  Dir := TidyMorrowind(MorrowindPage.Values[0]);
  if not IsMorrowind(Dir) then
    Problem('MorrowindMissing', '')
  else if not FolderBytes(Dir, Bytes) then
    Problem('MorrowindBadPath', Dir)
  else
  begin
    if MorrowindPage.Values[0] <> Dir then
      MorrowindPage.Values[0] := Dir;
    Result := True;
  end;
end;

function NextButtonClick(CurPageID: Integer): Boolean;
begin
  Result := True;
  if CurPageID = InstalledPage.ID then
  begin
    if not SideBySide then
    begin
      WizardForm.DirEdit.Text := PrevDir;
      Result := NotRunning(PrevDir);
    end
    else if CompareText(TargetDir, PrevDir) = 0 then
      WizardForm.DirEdit.Text := AddBackslash(ExtractFileDir(PrevDir)) + 'KINETIC-{#Version}';
  end
  else if CurPageID = wpSelectDir then
    Result := CheckDir(TargetDir)
  else if CurPageID = MorrowindPage.ID then
    Result := CheckMorrowind;
end;

// An option's name without the & of its keyboard letter.
function OptionName(const Name: String): String;
var
  Caption: String;
begin
  Caption := CustomMessage(Name);
  StringChangeEx(Caption, '&', '', True);
  Result := Caption;
end;

function UpdateReadyMemo(Space, NewLine, MemoUserInfoInfo, MemoDirInfo, MemoTypeInfo, MemoComponentsInfo,
  MemoGroupInfo, MemoTasksInfo: String): String;
var
  Version, Options, Patches: String;
  I: Integer;
begin
  Version := 'KINETIC {#Version}';
  if SideBySide then
    Version := Version + ' ' + FmtMessage(CustomMessage('ReadyBeside'), [PrevVersion])
  else if PrevDir <> '' then
    Version := Version + ' ' + FmtMessage(CustomMessage('ReadyUpdate'), [PrevVersion]);
  Options := '';
  if CameraCheck.Checked then
    Options := Options + Space + OptionName('Camera') + NewLine;
  if ModsCheck.Checked and FileExists(App + '\import-mods.ps1') then
    Options := Options + Space + OptionName('Mods') + NewLine;
  if DesktopCheck.Checked then
    Options := Options + Space + OptionName('Desktop') + NewLine;
  if StartMenuCheck.Checked then
    Options := Options + Space + OptionName('StartMenu') + NewLine;
  if Options = '' then
    Options := Space + CustomMessage('ReadyNothing') + NewLine;
  Patches := '';
  for I := 0 to GetArrayLength(PatchIds) - 1 do
    if PatchesPage.Values[I] then
      Patches := Patches + Space + PatchNames[I] + NewLine;
  Result := CustomMessage('ReadyVersion') + NewLine + Space + Version + NewLine + NewLine +
    CustomMessage('ReadyFolder') + NewLine + Space + TargetDir + NewLine + NewLine +
    CustomMessage('ReadyMorrowind') + NewLine + Space + MorrowindPage.Values[0] + NewLine + NewLine +
    CustomMessage('ReadyOptions') + NewLine + Options;
  if Patches <> '' then
    Result := Result + NewLine + CustomMessage('ReadyPatches') + NewLine + Patches;
end;

// The last check before anything is written; it also covers a game started
// while the wizard was open.
function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Bytes: AnsiString;
begin
  Result := '';
  PreparePages;
  if ExeInUse(TargetDir) then
    Result := FmtMessage(CustomMessage('Running'), [TargetDir])
  else if not IsMorrowind(MorrowindPage.Values[0]) then
    Result := CustomMessage('MorrowindMissing')
  else if not FolderBytes(MorrowindPage.Values[0], Bytes) then
    Result := FmtMessage(CustomMessage('MorrowindBadPath'), [MorrowindPage.Values[0]]);
end;

function WantDesktop: Boolean;
begin
  Result := DesktopCheck.Checked;
end;

function WantStartMenu: Boolean;
begin
  Result := StartMenuCheck.Checked;
end;

// ---------------------------------------------------------------------------
// Installing
//
// setup\files.txt lists what a version put in the folder, one
// "<SHA-256> <path>" line for each file.

function SameHash(const FileName, Hash: String): Boolean;
begin
  Result := False;
  try
    Result := CompareText(GetSHA256OfFile(FileName), Hash) = 0;
  except
    Log('Cannot read ' + FileName);
  end;
end;

// Before the new files: the old list, and a copy of a ragdoll.cfg the player edited.
procedure ReadOldVersion(const App: String);
var
  Config: String;
  Edited: Boolean;
  I: Integer;
begin
  SetArrayLength(OldFiles, 0);
  if FileExists(App + '\setup\files.txt') then
    if not LoadStringsFromFile(App + '\setup\files.txt', OldFiles) then
      SetArrayLength(OldFiles, 0);
  Config := App + '\ragdoll\ragdoll.cfg';
  if not FileExists(Config) then
    Exit;
  Edited := True;
  for I := 0 to GetArrayLength(OldFiles) - 1 do
    if CompareText(Copy(OldFiles[I], 66, Length(OldFiles[I])), 'ragdoll\ragdoll.cfg') = 0 then
      Edited := not SameHash(Config, Copy(OldFiles[I], 1, 64));
  if Edited then
    CopyFile(Config, Config + '.old', False);
end;

// Only a plain path inside the folder, and never one of the player's own.
function MayRemove(const Path: String): Boolean;
var
  Rest, First: String;
begin
  Rest := Path;
  First := TakePart(Rest, '\');
  Result := (First <> '') and not IsPersonal(First) and (Pos('..', Path) = 0) and (Pos(':', Path) = 0);
end;

// Removes what the older version installed and this one no longer ships. A file
// the player changed, added or owns stays.
procedure RemoveDropped(const App: String);
var
  NewFiles: TArrayOfString;
  Shipped: TStringList;
  Path, Dir: String;
  I: Integer;
begin
  if GetArrayLength(OldFiles) = 0 then
    Exit;
  if not LoadStringsFromFile(App + '\setup\files.txt', NewFiles) then
    Exit;
  Shipped := TStringList.Create;
  try
    Shipped.Sorted := True;
    for I := 0 to GetArrayLength(NewFiles) - 1 do
      Shipped.Add(LowerCase(Copy(NewFiles[I], 66, Length(NewFiles[I]))));
    for I := 0 to GetArrayLength(OldFiles) - 1 do
    begin
      Path := Copy(OldFiles[I], 66, Length(OldFiles[I]));
      if MayRemove(Path) and (Shipped.IndexOf(LowerCase(Path)) < 0) then
        if FileExists(App + '\' + Path) then
          if SameHash(App + '\' + Path, Copy(OldFiles[I], 1, 64)) then
          begin
            Log('Removing a file this version no longer has: ' + Path);
            DeleteFile(App + '\' + Path);
            // Folders it leaves empty (RemoveDir fails on any other).
            Dir := ExtractFileDir(App + '\' + Path);
            while (Length(Dir) > Length(App)) and RemoveDir(Dir) do
              Dir := ExtractFileDir(Dir);
          end;
    end;
  finally
    Shipped.Free;
  end;
end;

procedure WriteMorrowind(const App: String);
var
  Bytes: AnsiString;
  FileName: String;
begin
  FileName := App + '\morrowind-data.txt';
  // The line end on its own: nothing converts the path's bytes again.
  if FolderBytes(MorrowindPage.Values[0], Bytes) then
    if SaveStringToFile(FileName, Bytes, False) then
      if SaveStringToFile(FileName, #13#10, True) then
        Exit;
  Problem('CannotWrite', FileName);
end;

// mods.cfg, as the launcher makes it on its first run (import-mods.ps1).
procedure WriteMods(const App: String);
var
  Lines: TArrayOfString;
  Params: String;
  Code: Integer;
begin
  if FileExists(App + '\mods.cfg') then
    Exit;
  if ModsCheck.Checked and FileExists(App + '\import-mods.ps1') then
  begin
    Params := '-NoProfile -NonInteractive -ExecutionPolicy Bypass -File "' + App + '\import-mods.ps1" -Kinetic "' +
      App + '" -MorrowindData "' + MorrowindPage.Values[0] + '" -OpenMWCfg "' + OpenMWConfig + '" -Yes';
    if not Exec(ExpandConstant('{sys}\WindowsPowerShell\v1.0\powershell.exe'), Params, App, SW_HIDE,
      ewWaitUntilTerminated, Code) then
      Code := -1;
    // If it failed there is no mods.cfg, and the launcher asks on its first run.
    Log('import-mods.ps1: exit code ' + IntToStr(Code));
    Exit;
  end;
  SetArrayLength(Lines, 0);
  AddLine(Lines, '# KINETIC mods: the data=, content=, fallback-archive= and groundcover= lines of openmw.cfg.');
  AddLine(Lines, '# A line starting with # is off: remove the # to load it. Morrowind, Tribunal and');
  AddLine(Lines, '# Bloodmoon are loaded already. Run KINETIC-Mods.cmd to import your OpenMW list again.');
  SaveLines(App + '\mods.cfg', Lines);
end;

// The chosen patches as a block at the end of mods.cfg. The rest of the file
// keeps its bytes (it is in the console's code page).
procedure WritePatches(const App: String);
var
  Mods, Block, Folder: AnsiString;
  Contents, Content, FileName: String;
  First, Last, I: Integer;
begin
  FileName := App + '\mods.cfg';
  Mods := '';
  if FileExists(FileName) then
    if not LoadStringFromFile(FileName, Mods) then
      Exit;
  First := Pos(PatchesBegin, Mods);
  Last := Pos(PatchesEnd, Mods);
  if (First = 0) and (GetArrayLength(PatchIds) = 0) then
    Exit;
  if (First > 0) and (Last > First) then
    // With the line end after it.
    Delete(Mods, First, Last - First + Length(PatchesEnd) + 2);
  Block := '';
  for I := 0 to GetArrayLength(PatchIds) - 1 do
  begin
    if not PatchesPage.Values[I] then
      DelTree(App + '\mod-patches\' + PatchIds[I], True, True, True)
    else if FolderBytes(App + '\mod-patches\' + PatchIds[I], Folder) then
    begin
      Block := Block + 'data=' + Folder + #13#10;
      Contents := PatchContents[I];
      while Contents <> '' do
      begin
        Content := TakePart(Contents, '|');
        Block := Block + 'content=' + AnsiString(Content) + #13#10;
      end;
    end;
  end;
  if Block <> '' then
    Block := PatchesBegin + #13#10 + Block + PatchesEnd + #13#10;
  if SaveStringToFile(FileName, Mods, False) then
    if SaveStringToFile(FileName, Block, True) then
      Exit;
  Problem('CannotWrite', FileName);
end;

function YesNo(const Value: Boolean): String;
begin
  Result := '0';
  if Value then
    Result := '1';
end;

// What the next setup needs to know about this folder.
procedure WriteInstallIni(const App: String);
var
  Ini: String;
  I: Integer;
begin
  Ini := App + '\setup\install.ini';
  SetIniString('KINETIC', 'AppId', GetAppId(''), Ini);
  SetIniString('KINETIC', 'Version', '{#Version}', Ini);
  SetIniString('KINETIC', 'Channel', '{#Channel}', Ini);
  SetIniString('Options', 'Desktop', YesNo(DesktopCheck.Checked), Ini);
  SetIniString('Options', 'StartMenu', YesNo(StartMenuCheck.Checked), Ini);
  for I := 0 to GetArrayLength(PatchIds) - 1 do
    SetIniString('Patches', PatchIds[I], YesNo(PatchesPage.Values[I]), Ini);
end;

procedure CurStepChanged(CurStep: TSetupStep);
var
  App: String;
begin
  if (CurStep <> ssInstall) and (CurStep <> ssPostInstall) then
    Exit;
  App := ExpandConstant('{app}');
  if CurStep = ssInstall then
  begin
    ReadOldVersion(App);
    Exit;
  end;
  RemoveDropped(App);
  WriteMorrowind(App);
  if CameraCheck.Checked <> CameraIsOn(App) then
  begin
    SetCamera(App + '\kinetic-switches.cfg', CameraCheck.Checked, True);
    SetCamera(App + '\kinetic-tuning.cfg', CameraCheck.Checked, False);
  end;
  WriteMods(App);
  WritePatches(App);
  // An update with the box unticked takes the older version's shortcuts away.
  if not WantDesktop then
    DeleteFile(ExpandConstant('{userdesktop}\') + GetTitle('') + '.lnk');
  if not WantStartMenu then
    DelTree(ExpandConstant('{userprograms}\') + GetTitle(''), True, True, True);
  WriteInstallIni(App);
end;

// ---------------------------------------------------------------------------
// Uninstalling

function InitializeUninstall: Boolean;
begin
  Result := NotRunning(ExpandConstant('{app}'));
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
var
  App, Names, Name: String;
begin
  App := ExpandConstant('{app}');
  if CurUninstallStep = usUninstall then
  begin
    // A silent uninstall keeps them without asking.
    KeepPersonal := True;
    if not UninstallSilent then
      KeepPersonal := MsgBox(FmtMessage(CustomMessage('UninstallKeep'), [App]), mbConfirmation,
        MB_YESNO or MB_DEFBUTTON1) <> IDNO;
  end;
  if CurUninstallStep <> usPostUninstall then
    Exit;
  DeleteFile(App + '\setup\install.ini');
  RemoveDir(App + '\setup');
  if not KeepPersonal then
  begin
    DeleteFile(App + '\ragdoll\ragdoll.cfg.old');
    Names := PersonalNames;
    while Names <> '' do
    begin
      Name := TakePart(Names, '|');
      if DirExists(App + '\' + Name) then
        DelTree(App + '\' + Name, True, True, True)
      else
        DeleteFile(App + '\' + Name);
    end;
  end;
  RemoveDir(App + '\ragdoll');
  // Only if nothing of the player's is left in it.
  RemoveDir(App);
end;

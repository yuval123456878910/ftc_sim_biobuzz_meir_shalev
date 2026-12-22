package com.qualcomm.robotcore.util;

import fi.iki.elonen.NanoHTTPD;
import java.io.IOException;

public interface WebHandler {
    NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) throws IOException, NanoHTTPD.ResponseException;
}
